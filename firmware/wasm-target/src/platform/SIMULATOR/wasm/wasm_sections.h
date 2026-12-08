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

// Included before every source file of the WASM build (-include, see WASM.mk).
//
// pg.h places the parameter group registry in the sections ".pg_registry" and
// ".pg_resetdata" and expects the linker script to define their bounds. The
// WebAssembly linker has no linker scripts; it defines __start_<name> and
// __stop_<name> only for sections named like C identifiers. This renames the
// sections and points the bound symbols at the linker's.

#pragma once

#include "pg/pg.h"

#undef PG_REGISTER_ATTRIBUTES
#define PG_REGISTER_ATTRIBUTES __attribute__ ((section("pg_registry"), used, aligned(4)))
#undef PG_RESETDATA_ATTRIBUTES
#define PG_RESETDATA_ATTRIBUTES __attribute__ ((section("pg_resetdata"), used, aligned(2)))

extern const pgRegistry_t __start_pg_registry[];
extern const pgRegistry_t __stop_pg_registry[];
extern const uint8_t __start_pg_resetdata[];
extern const uint8_t __stop_pg_resetdata[];

#define __pg_registry_start __start_pg_registry
#define __pg_registry_end __stop_pg_registry
#define __pg_resetdata_start __start_pg_resetdata
#define __pg_resetdata_end __stop_pg_resetdata
