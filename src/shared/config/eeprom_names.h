// Header-only: the names of this build's Betaflight EEPROMs and of their
// layout, shared by the server and the tests.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

// Betaflight writes its parameter groups as they lie in memory, so an EEPROM
// is readable only by a build with the same layout (docs/DECISIONS.md,
// "Adding a platform: the player's data folder"). The Vita's compiler makes
// enums one byte, a desktop's four (docs/VITA.md). Betaflight 2026.12 changed
// many parameter groups against the 2025.12 builds, so its EEPROMs have
// their own names too: a quad saved by a 2025.12 build is never loaded with a
// scrambled layout, and its configuration comes over as text (<quad>.diff.txt).
#if defined(__vita__)
#define LIBFPV_EEPROM_LAYOUT "vita-bf2026-12"
#define LIBFPV_EEPROM_EXT ".vita.bf2026-12.eeprom"
#else
#define LIBFPV_EEPROM_LAYOUT "desktop-bf2026-12"
#define LIBFPV_EEPROM_EXT ".bf2026-12.eeprom"
#endif

// Every EEPROM name of every layout, longest first: what follows the quad's
// file name.
#define LIBFPV_EEPROM_EXTS {".vita.bf2026-12.eeprom", ".bf2026-12.eeprom", ".vita.eeprom", ".eeprom"}
