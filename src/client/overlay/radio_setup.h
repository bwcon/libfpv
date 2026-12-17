// libfpv - the guided radio setup without the overlay (fpv_radio_setup_*):
// the wizard, the radio it sets up, and saving the result. The overlay
// saves with the same function.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>

#include "libfpv.h"
#include "overlay/radio_wizard.h"

namespace fpv {

// Saves a finished wizard's mapping: flight input switches to the radio.
// `previous` is the radio's mapping before a full setup, whose game controls
// (and bomb switches) that still fit are kept.
void saveRadioSetup(InputManager &input, const RadioWizard &wizard, const DeviceMapping &previous);

// Called with the API mutex held.
class RadioSetup {
public:
    explicit RadioSetup(InputManager &input) : m_input(input) {}

    // The full setup of the connected radio, from the beginning: the one in
    // use, else the first that needs setup, else the first. False: no radio.
    bool start();
    void cancel();
    bool active() const { return m_wizard.active() && !m_saved; }  // flight input is held
    bool done() const { return m_wizard.active() && m_saved; }

    // While active. False when refused: hint() says why.
    bool next();
    bool skip();
    bool back();
    bool setMomentary(bool on);
    bool takeConflict(bool replace);
    const std::string &hint() const;

    // Reads the radio and fills `out` (struct_size too).
    void get(fpv_radio_setup &out);

private:
    bool poll();  // feeds the wizard; false while the radio is unplugged
    bool finishStep(bool ok);  // saves when that was the last step

    InputManager &m_input;
    RadioWizard m_wizard;
    DeviceMapping m_previous;
    RawDevice m_dev;  // as last read
    bool m_connected = false;
    bool m_saved = false;
    std::string m_hint;
};

}  // namespace fpv
