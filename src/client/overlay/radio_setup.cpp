// libfpv - the guided radio setup without the overlay (fpv_radio_setup_*).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "overlay/radio_setup.h"

#include <cstdio>

namespace fpv {

namespace {

using Step = RadioWizard::Step;
// the public steps are the wizard's, up to the last one every build has
static_assert((int)Step::Rest == FPV_RADIO_SETUP_REST && (int)Step::Throttle == FPV_RADIO_SETUP_THROTTLE &&
                  (int)Step::Calibrate == FPV_RADIO_SETUP_CALIBRATE && (int)Step::ArmSwitch == FPV_RADIO_SETUP_ARM &&
                  (int)Step::OsdSwitch == FPV_RADIO_SETUP_OSD_OFF,
              "fpv_radio_setup_step follows RadioWizard::Step");

// Copies `s`, cut between characters if it is too long.
template <size_t N>
void copyText(char (&out)[N], const std::string &s) {
    size_t n = s.size();
    if (n >= N) {
        n = N - 1;
        while (n > 0 && ((unsigned char)s[n] & 0xC0) == 0x80) n--;
    }
    snprintf(out, N, "%.*s", (int)n, s.c_str());
}

}  // namespace

void saveRadioSetup(InputManager &input, const RadioWizard &w, const DeviceMapping &previous) {
    DeviceMapping m = w.mapping();
    if (w.controlsOnly()) {
        // only the controls set up here change, whatever else is set up now
        DeviceMapping cur;
        if (input.getMapping(m.guid, cur)) {
            std::vector<std::string> names;
            for (const ControlDesc &c : w.controlsBeingSetUp()) names.push_back(c.name);
            RadioWizard::mergeControls(cur, m, names, false);
            m = cur;
        }
    } else {
        // a new full setup keeps the game controls (of every game) that still fit
#if defined(LIBFPV_KAMIKAZE)
        if (!w.bombSwitchesOnly())
#endif
            RadioWizard::mergeControls(m, previous, RadioWizard::controlNames(previous), true);
    }
#if defined(LIBFPV_KAMIKAZE)
    if (w.controlsOnly()) {
    } else if (w.bombSwitchesOnly()) {
        // only AUX7 / AUX8 change, whatever else is set up now
        DeviceMapping cur;
        if (input.getMapping(m.guid, cur)) {
            RadioWizard::mergeBombSwitches(cur, m, false);
            m = cur;
        }
    } else if (!w.withBombSwitches()) {
        // a new full setup keeps the bomb switches that still fit
        // (one that asked for them has them, or the player skipped them)
        RadioWizard::mergeBombSwitches(m, previous, true);
    }
#endif
    // what a "Replace" unbound, also outside the part merged above
    w.applyReplaced(m);
    input.setMapping(m);
    input.setWizardActive(false);
}

bool RadioSetup::start() {
    const std::string preferred = m_input.preferredGuid(), inUse = m_input.status().radioGuid;
    const std::vector<RawDevice> devs = m_input.devicesSnapshot();
    const RawDevice *best = nullptr;
    DeviceMapping previous;
    int bestRank = 0;
    for (const RawDevice &d : devs) {
        DeviceMapping m;
        const bool mapped = m_input.getMapping(d.guid, m) && m.complete;
        const bool radio = d.looksLikeRadio || mapped;
        int rank;
        if (!radio && d.isGamepad) rank = 0;
        else if (d.guid == preferred) rank = 5;  // what the player flies with, set up or not
        else if (d.guid == inUse) rank = 4;
        else if (radio) rank = mapped ? 2 : 3;
        else rank = 1;  // a joystick of an unknown name: perhaps a dongle
        if (rank > bestRank) {
            best = &d;
            bestRank = rank;
            previous = m;
        }
    }
    if (!best) return false;
    m_dev = *best;
    m_connected = true;
    m_previous = previous;
    m_wizard.start(m_dev);
    m_saved = false;
    m_hint.clear();
    m_input.setWizardActive(true);
    return true;
}

void RadioSetup::cancel() {
    if (active()) m_input.setWizardActive(false);
    m_wizard.cancel();
}

bool RadioSetup::poll() {
    m_connected = false;
    for (const RawDevice &d : m_input.devicesSnapshot()) {
        if (d.guid != m_wizard.guid()) continue;
        m_dev = d;
        m_connected = true;
        m_wizard.update(m_dev);
        if (m_wizard.detected()) m_hint.clear();  // what it asked for has happened
        break;
    }
    return m_connected;
}

const std::string &RadioSetup::hint() const {
    static const std::string unplugged = "The radio was disconnected. Plug it back in to continue.";
    return m_connected || done() ? m_hint : unplugged;
}

bool RadioSetup::finishStep(bool ok) {
    if (ok && m_wizard.step() == Step::Done && !m_saved) {
        saveRadioSetup(m_input, m_wizard, m_previous);
        m_saved = true;
    }
    return ok;
}

bool RadioSetup::next() { return poll() && finishStep(m_wizard.next(m_hint)); }

bool RadioSetup::skip() {
    if (!m_wizard.canSkip()) {
        m_hint = "This step cannot be skipped.";
        return false;
    }
    m_hint.clear();
    m_wizard.skip();
    return finishStep(true);
}

bool RadioSetup::back() {
    m_hint.clear();
    m_wizard.back();
    return true;
}

bool RadioSetup::setMomentary(bool on) {
    if (!m_wizard.momentaryChoice()) {
        m_hint = "This step sets up no switch.";
        return false;
    }
    // setting it forgets what was detected: not for a host that sets it every frame
    if (on != m_wizard.momentary()) m_wizard.setMomentary(on);
    return true;
}

bool RadioSetup::takeConflict(bool replace) {
    if (!poll()) return false;
    if (!m_wizard.hasConflict()) {
        m_hint = "No switch or button that is already used was moved.";
        return false;
    }
    return finishStep(m_wizard.takeConflict(replace, m_hint));
}

void RadioSetup::get(fpv_radio_setup &out) {
    out = fpv_radio_setup{};
    out.struct_size = sizeof(out);
    if (!m_wizard.active()) return;
    poll();
    const Step step = m_wizard.step();
    out.active = active();
    out.done = done();
    out.step = step == Step::Done ? FPV_RADIO_SETUP_DONE : (fpv_radio_setup_step)(int)step;
    out.progress = m_wizard.progress();
    copyText(out.device_name, m_dev.name);
    copyText(out.title, m_wizard.title());
    // the wizard's own last text is about the overlay's window
    copyText(out.instruction, done() ? "Your radio is mapped. Throttle down and flip the arm switch to arm."
                                     : m_wizard.instruction());
    out.detected = m_wizard.detected();
    copyText(out.detected_label, m_wizard.detectedLabel());
    out.can_skip = m_wizard.canSkip();
    out.momentary_choice = m_wizard.momentaryChoice();
    out.momentary = m_wizard.momentary();
    copyText(out.conflict, m_wizard.conflictText(m_input.controls()));
    copyText(out.hint, hint());
    if (!m_connected) return;
    const int channels[4] = {kThrottle, kYaw, kPitch, kRoll};
    for (int i = 0; i < 4; i++) {
        ChannelBinding b = m_wizard.mapping().channels[channels[i]];
        if (b.axis < 0) b = m_wizard.liveStick(channels[i]);  // the one this step sets up moves too
        if (b.axis >= 0 && b.axis < (int)m_dev.axes.size()) {
            // before the endpoints are known its centre is where it rests: the bottom
            if (channels[i] == kThrottle) b.center = 0.5f * (b.min + b.max);
            out.sticks[i] = applyCalibration(b, m_dev.axes[b.axis]);
        } else {
            // not seen yet: at rest. The raw axes are in the radio's own channel order (AETR, TAER...), not this one
            out.sticks[i] = channels[i] == kThrottle ? -1.0f : 0.0f;
        }
    }
}

}  // namespace fpv
