/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Serial ports for the WASM platform.
//
// io/serial.c opens simulator ports with serTcpOpen(). On SITL that is a TCP
// server per UART (serial_tcp.c). Here each UART is a pair of ring buffers that
// the page reads and writes with bf_uart_rx() and bf_uart_tx(), for example to
// connect the Configurator to UART1 (MSP).

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <emscripten.h>

#include "platform.h"

#include "common/utils.h"

#include "io/serial.h"
#include "drivers/serial_tcp.h"

static const struct serialPortVTable wasmSerialVTable;
static tcpPort_t wasmSerialPorts[SERIAL_PORT_COUNT];

serialPort_t *serTcpOpen(serialPortIdentifier_e identifier, serialReceiveCallbackPtr rxCallback, void *rxCallbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    const int id = findSerialPortIndexByIdentifier(identifier);
    if (id < 0 || id >= (int)ARRAYLEN(wasmSerialPorts)) {
        return NULL;
    }

    tcpPort_t *s = &wasmSerialPorts[id];
    s->id = id;
    s->connected = true;

    s->port.vTable = &wasmSerialVTable;
    s->port.rxBufferHead = s->port.rxBufferTail = 0;
    s->port.txBufferHead = s->port.txBufferTail = 0;
    s->port.rxBufferSize = RX_BUFFER_SIZE;
    s->port.txBufferSize = TX_BUFFER_SIZE;
    s->port.rxBuffer = s->rxBuffer;
    s->port.txBuffer = s->txBuffer;
    s->port.rxCallback = rxCallback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;

    return (serialPort_t *)s;
}

static uint32_t wasmSerialRxWaiting(const serialPort_t *instance)
{
    if (instance->rxBufferHead >= instance->rxBufferTail) {
        return instance->rxBufferHead - instance->rxBufferTail;
    }
    return instance->rxBufferSize + instance->rxBufferHead - instance->rxBufferTail;
}

static uint32_t wasmSerialTxUsed(const serialPort_t *instance)
{
    if (instance->txBufferHead >= instance->txBufferTail) {
        return instance->txBufferHead - instance->txBufferTail;
    }
    return instance->txBufferSize + instance->txBufferHead - instance->txBufferTail;
}

static void wasmSerialSend(serialPort_t *instance);

static uint32_t wasmSerialTxFree(const serialPort_t *instance)
{
    wasmSerialSend((serialPort_t *)instance);
    return (instance->txBufferSize - 1) - wasmSerialTxUsed(instance);
}

// Bytes "on the wire": the UART has sent them and the page has not read them
// yet. The firmware waits for the transmit buffer to empty (for example before
// rebooting), so sending must not depend on the page running.
#define WIRE_SIZE 16384
typedef struct {
    uint8_t data[WIRE_SIZE];
    uint32_t head;
    uint32_t tail;
} wire_t;
static wire_t wire[SERIAL_PORT_COUNT];

static void wasmSerialSend(serialPort_t *instance)
{
    wire_t *w = &wire[((tcpPort_t *)instance)->id];
    while (instance->txBufferTail != instance->txBufferHead) {
        const uint32_t next = (w->head + 1) % WIRE_SIZE;
        if (next == w->tail) {
            w->tail = (w->tail + 1) % WIRE_SIZE; // nobody is reading: drop the oldest
        }
        w->data[w->head] = instance->txBuffer[instance->txBufferTail];
        w->head = next;
        instance->txBufferTail = (instance->txBufferTail + 1) % instance->txBufferSize;
    }
}

static bool wasmSerialTxEmpty(const serialPort_t *instance)
{
    wasmSerialSend((serialPort_t *)instance);
    return true;
}

static uint8_t wasmSerialRead(serialPort_t *instance)
{
    const uint8_t ch = instance->rxBuffer[instance->rxBufferTail];
    instance->rxBufferTail = (instance->rxBufferTail + 1) % instance->rxBufferSize;
    return ch;
}

static void wasmSerialWrite(serialPort_t *instance, uint8_t ch)
{
    if (wasmSerialTxFree(instance) == 0) {
        return;
    }
    instance->txBuffer[instance->txBufferHead] = ch;
    instance->txBufferHead = (instance->txBufferHead + 1) % instance->txBufferSize;
}

static const struct serialPortVTable wasmSerialVTable = {
    .serialWrite = wasmSerialWrite,
    .serialTotalRxWaiting = wasmSerialRxWaiting,
    .serialTotalTxFree = wasmSerialTxFree,
    .serialRead = wasmSerialRead,
    .serialSetBaudRate = NULL,
    .isSerialTransmitBufferEmpty = wasmSerialTxEmpty,
    .setMode = NULL,
    .setCtrlLineStateCb = NULL,
    .setBaudRateCb = NULL,
    .writeBuf = NULL,
    .beginWrite = NULL,
    .endWrite = NULL,
};

// Transfer buffer shared with the page for bf_uart_rx() and bf_uart_tx()
static uint8_t transfer[RX_BUFFER_SIZE];

EMSCRIPTEN_KEEPALIVE uint8_t *bf_uart_buffer(void)
{
    return transfer;
}

EMSCRIPTEN_KEEPALIVE int bf_uart_count(void)
{
    return (int)ARRAYLEN(wasmSerialPorts);
}

// Page -> firmware: give `length` bytes from the transfer buffer to UART `index`
// (0 = UART1). Returns the number of bytes accepted.
EMSCRIPTEN_KEEPALIVE int bf_uart_rx(int index, int length)
{
    if (index < 0 || index >= (int)ARRAYLEN(wasmSerialPorts) || !wasmSerialPorts[index].port.vTable) {
        return 0;
    }
    serialPort_t *port = &wasmSerialPorts[index].port;
    int accepted = 0;
    for (int i = 0; i < length && i < (int)sizeof(transfer); i++) {
        const uint32_t next = (port->rxBufferHead + 1) % port->rxBufferSize;
        if (next == port->rxBufferTail) {
            break; // full
        }
        port->rxBuffer[port->rxBufferHead] = transfer[i];
        port->rxBufferHead = next;
        accepted++;
    }
    return accepted;
}

// Firmware -> page: move up to the transfer buffer size of sent bytes from
// UART `index` into the transfer buffer. Returns the number of bytes.
EMSCRIPTEN_KEEPALIVE int bf_uart_tx(int index)
{
    if (index < 0 || index >= (int)ARRAYLEN(wasmSerialPorts) || !wasmSerialPorts[index].port.vTable) {
        return 0;
    }
    wasmSerialSend(&wasmSerialPorts[index].port);
    wire_t *w = &wire[index];
    int n = 0;
    while (w->tail != w->head && n < (int)sizeof(transfer)) {
        transfer[n++] = w->data[w->tail];
        w->tail = (w->tail + 1) % WIRE_SIZE;
    }
    return n;
}
