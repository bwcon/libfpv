// The input device the pilot picks in the Radio tab ("Fly with"), and the
// radio setup the host draws (fpv_radio_setup_*).
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <vector>

#include "input/input.h"
#include "overlay/radio_setup.h"

static int g_failures = 0, g_checks = 0;
#define CHECK(c, ...) \
    do { \
        g_checks++; \
        if (!(c)) { \
            g_failures++; \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__); \
            std::printf("\n"); \
        } \
    } while (0)

namespace fpv {
// No SDL or browser input in this test.
std::unique_ptr<DeviceBackend> createSdlBackend() { return nullptr; }
std::unique_ptr<DeviceBackend> createWebBackend() { return nullptr; }
}  // namespace fpv

using namespace fpv;

struct FakeBackend : DeviceBackend {
    std::vector<RawDevice> *devices;
    explicit FakeBackend(std::vector<RawDevice> *d) : devices(d) {}
    bool init(std::string &) override { return true; }
    void shutdown() override {}
    void poll(std::vector<RawDevice> &out) override { out = *devices; }
};

// The radio setup the host draws (fpv_radio_setup_*): its class, without
// the library. Axes: 0 roll, 1 pitch, 2 throttle, 3 yaw (reversed), 4 arm.
static void testRadioSetup(const std::string &dir) {
    RawDevice radio, pad;
    radio.guid = "setup-radio";
    radio.name = "Radio to set up";
    radio.looksLikeRadio = true;
    radio.axes = {0, 0, -1, 0, -1, -1};
    radio.buttons = {0, 0};
    pad.guid = "setup-pad";
    pad.name = "Virtual Gamepad";
    pad.isGamepad = true;
    std::vector<RawDevice> devices = {pad};
    InputManager im;
    im.setDataDir(dir);
    im.setPreferred("", "");
    im.setBackend(std::make_unique<FakeBackend>(&devices));
    float out[kChannelCount];
    bool lost = false;
    double t = 10;
    RadioSetup setup(im);
    fpv_radio_setup s;
    auto read = [&] {
        im.update(t += 0.01, 0.01f, out, lost);
        setup.get(s);
        // every text fits its field whole
        CHECK(std::strlen(s.instruction) < sizeof(s.instruction) - 1 && std::strlen(s.title) < sizeof(s.title) - 1 &&
                  std::strlen(s.hint) < sizeof(s.hint) - 1 && std::strlen(s.detected_label) < sizeof(s.detected_label) - 1,
              "a text is cut at step %d", s.step);
    };

    read();
    CHECK(!s.active && !s.done && s.step == FPV_RADIO_SETUP_NONE, "nothing before start");
    CHECK(!setup.start(), "a gamepad is no radio");

    // the radio that needs setup before the one that has it but doesn't fly
    RawDevice other = radio;
    other.guid = "other-radio";
    DeviceMapping om;
    om.guid = other.guid;
    om.complete = true;
    im.setMapping(om);
    devices = {pad, other, radio};
    im.setHostChannels(out, 4, t + 0.01);  // the host flies: no radio is in use
    im.update(t += 0.01, 0.01f, out, lost);
    CHECK(setup.start(), "start");
    read();
    CHECK(std::string(s.device_name) == "Radio to set up", "the one that needs setup: %s", s.device_name);
    im.clearHostChannels();
    im.update(t += 0.01, 0.01f, out, lost);
    CHECK(setup.start(), "start again");
    setup.get(s);
    CHECK(im.status().radioGuid == "other-radio", "the set-up radio flies");
    CHECK(setup.active() && s.step == FPV_RADIO_SETUP_REST, "over from the start");
    setup.cancel();
    CHECK(!setup.active() && !setup.done(), "cancelled");
    im.forgetMapping(other.guid);
    DeviceMapping none;
    CHECK(!im.getMapping(radio.guid, none), "a cancelled setup saves nothing");

    // a game control set up before is kept, if it still fits
    DeviceMapping before;
    before.guid = radio.guid;
    before.controls["game.use"].button = 1;
    im.setMapping(before);
    devices = {radio};
    RawDevice &d = devices[0];
    read();
    CHECK(setup.start(), "start the full setup");
    read();
    CHECK(s.active && s.step == FPV_RADIO_SETUP_REST && s.sticks[0] == -1 && s.sticks[2] == 0, "sticks at rest before the mapping");
    CHECK(setup.next(), "rest");
    read();
    CHECK(s.step == FPV_RADIO_SETUP_THROTTLE && !s.detected && !s.can_skip && !s.hint[0], "throttle step");
    CHECK(!setup.next() && !setup.hint().empty(), "refused before the stick moved");
    read();
    CHECK(s.hint[0] && s.step == FPV_RADIO_SETUP_THROTTLE, "the hint stays to be drawn");
    CHECK(!setup.skip() && !setup.setMomentary(true) && !setup.takeConflict(true), "a stick has none of these");
    struct { int axis; float up, rest; } const sticks[] = {{2, 1, -1}, {3, -1, 0}, {1, 1, 0}, {0, 1, 0}};
    for (auto &k : sticks) {
        // the stick of this step moves in the picture before Next, the later ones rest
        const int i = (int)(&k - sticks);
        read();
        CHECK(s.sticks[i] == (i ? 0.0f : -1.0f), "stick %d rests until it is seen: %.2f", i, s.sticks[i]);
        d.axes[k.axis] = 0.8f * k.up;
        read();
        CHECK(std::fabs(s.sticks[i] - 0.8f) < 1e-3f, "stick %d moves in its own step: %.2f", i, s.sticks[i]);
        for (int j = i + 1; j < 4; j++) CHECK(s.sticks[j] == 0, "stick %d rests in step %d: %.2f", j, i, s.sticks[j]);
        d.axes[k.axis] = k.rest + 0.1f * (k.up - k.rest);
        read();
        CHECK(!s.detected && std::fabs(s.sticks[i] - (i ? 0.1f : -0.8f)) < 1e-3f, "stick %d on its way back: %.2f", i, s.sticks[i]);
        d.axes[k.axis] = k.up;
        read();
        CHECK(s.detected && s.detected_label[0] && !s.hint[0], "axis %d seen", k.axis);
        CHECK(setup.next(), "axis %d", k.axis);
        read();
        d.axes[k.axis] = k.rest;
    }
    CHECK(s.step == FPV_RADIO_SETUP_CALIBRATE && s.sticks[3] == 1, "sweep, roll still right: %.2f", s.sticks[3]);
    read();
    CHECK(s.sticks[0] == -1 && s.sticks[1] == 0, "throttle down, yaw centred: %.2f %.2f", s.sticks[0], s.sticks[1]);
    for (float v : {-1.0f, 1.0f}) {
        for (int a = 0; a < 4; a++) d.axes[a] = v;
        read();
    }
    CHECK(s.sticks[0] == 1 && s.sticks[1] == -1, "reversed yaw: %.2f", s.sticks[1]);
    CHECK(out[kThrottle] == -1 && out[kAux1] == -1, "the sticks fly nothing meanwhile");
    d.axes = radio.axes;
    read();
    CHECK(setup.next(), "calibrate");
    d.axes[4] = 1;
    read();
    CHECK(s.step == FPV_RADIO_SETUP_ARM && s.detected && s.momentary_choice && !s.momentary, "arm switch seen");
    CHECK(setup.next(), "arm");
    d.axes[4] = -1;
    read();
    d.axes[4] = 1;
    read();
    CHECK(s.step == FPV_RADIO_SETUP_ANGLE && s.can_skip && s.conflict[0] && !s.detected, "the arm switch again: conflict");
    d.axes[4] = -1;
    CHECK(setup.setMomentary(true), "a button");
    d.buttons[0] = 1;
    read();
    CHECK(setup.setMomentary(true), "set every frame");
    d.buttons[0] = 0;
    read();
    CHECK(s.momentary && s.detected && !s.conflict[0], "the press is kept after the release");
    devices.clear();  // unplugged
    read();
    CHECK(s.active && s.hint[0] && !setup.next(), "unplugged: waits");
    devices = {radio};
    read();
    CHECK(!s.hint[0] && s.detected, "plugged in again");
    CHECK(setup.next(), "angle");
    CHECK(setup.skip(), "beeper skipped");
    CHECK(setup.back(), "back to it");
    read();
    CHECK(s.step == FPV_RADIO_SETUP_BEEPER, "at the beeper, got %d", s.step);
    for (int i = 0; i < 4; i++) {
        read();
        CHECK(s.active && setup.skip(), "skip %d", i);
    }
    read();
    CHECK(!s.active && s.done && s.step == FPV_RADIO_SETUP_DONE && s.progress == 1, "done");
    DeviceMapping saved;
    InputManager reread;
    reread.setDataDir(dir);
    CHECK(reread.getMapping(radio.guid, saved) && saved.complete, "saved to the mappings file");
    CHECK(saved.channels[kThrottle].axis == 2 && saved.channels[kYaw].axis == 3 && saved.channels[kYaw].inverted &&
              saved.channels[kAux1].axis == 4 && saved.channels[kAux2].button == 0 && saved.channels[kAux2].toggle,
          "the mapping");
    CHECK(saved.controls.count("game.use") == 1, "the game control is kept");
    devices[0].axes[4] = 1;
    read();
    CHECK(im.status().radioGuid == radio.guid && out[kAux1] == 1, "the radio flies");
    setup.cancel();
    read();
    CHECK(!s.done, "done cleared");
}

int main() {
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / "libfpv-input-test";
    fs::remove_all(dir);
    fs::create_directories(dir);

    RawDevice radio, pad;
    radio.guid = "radio-guid";
    radio.name = "FrSky Simulator";
    radio.looksLikeRadio = true;
    radio.axes.assign(8, 0.0f);
    pad.guid = "pad-guid";
    pad.name = "Virtual Gamepad";
    pad.isGamepad = true;
    std::vector<RawDevice> devices = {radio, pad};

    float out[kChannelCount];
    bool lost = false;
    {
        InputManager im;
        im.setDataDir(dir.string());
        im.setBackend(std::make_unique<FakeBackend>(&devices));
        im.update(1.0, 0.01f, out, lost);
        CHECK(im.status().source == InputSource::Gamepad, "automatic: the gamepad flies the unmapped radio's place");

        im.setPreferred(radio.guid, radio.name);
        im.update(1.1, 0.01f, out, lost);
        InputStatus st = im.status();
        CHECK(st.source != InputSource::Gamepad, "chosen radio: the gamepad no longer flies");
        CHECK(!st.preferredMissing, "chosen radio connected");
        CHECK(st.needsSetup, "chosen radio still needs setup");

        devices = {pad};  // the radio's dongle drops out
        im.update(1.2, 0.01f, out, lost);
        st = im.status();
        CHECK(st.preferredMissing && st.preferredName == "FrSky Simulator", "missing radio reported: '%s'",
              st.preferredName.c_str());
        CHECK(st.source == InputSource::Keyboard, "only the keyboard takes over, not the gamepad");
    }
    {
        InputManager im;  // the choice survives a restart
        im.setDataDir(dir.string());
        CHECK(im.preferredGuid() == "radio-guid", "choice remembered: '%s'", im.preferredGuid().c_str());
        im.setPreferred("", "");
        CHECK(im.preferredGuid().empty(), "back to automatic");
    }
    {
        // AUX2 on axis 6: as a switch it is either end; as a range (a
        // 3-position switch) its middle gives Betaflight the middle.
        InputManager im;
        im.setDataDir(dir.string());
        RawDevice r = radio;
        devices = {r};
        im.setBackend(std::make_unique<FakeBackend>(&devices));
        im.setPreferred(r.guid, r.name);
        DeviceMapping m;
        m.guid = r.guid;
        m.name = r.name;
        m.complete = true;
        for (int c = 0; c < 4; c++) m.channels[c].axis = c;
        ChannelBinding &aux2 = m.channels[kAux2];
        aux2.axis = 5;
        aux2.min = -1, aux2.center = 0, aux2.max = 1;
        im.setMapping(m);
        devices[0].axes[5] = 0.05f;  // the middle position
        im.update(2.0, 0.01f, out, lost);
        CHECK(out[kAux2] == -1.0f || out[kAux2] == 1.0f, "switch: an end, got %.2f", out[kAux2]);
        const InputStatus now = im.status();
        CHECK(now.sticks[0] == out[kRoll] && now.sticks[1] == out[kPitch] && now.sticks[2] == out[kThrottle] && now.sticks[3] == out[kYaw],
              "the status has the sticks, roll first");
        aux2.analog = true;
        im.setMapping(m);
        im.update(2.1, 0.01f, out, lost);
        CHECK(out[kAux2] > -0.2f && out[kAux2] < 0.2f, "range: the middle, got %.2f", out[kAux2]);
        devices[0].axes[5] = 1.0f;
        im.update(2.2, 0.01f, out, lost);
        CHECK(out[kAux2] > 0.95f, "range: the high end, got %.2f", out[kAux2]);
        DeviceMapping back;
        InputManager reread;
        reread.setDataDir(dir.string());
        CHECK(reread.getMapping(r.guid, back) && back.channels[kAux2].analog, "range kept in the mappings file");
    }
    {  // the same radio under two names: SDL puts a checksum of the name into the id
        const std::string first = "030063cd830400002057000000000000", again = "03006a97830400002057000000000000";
        CHECK(stableGuid(first) == stableGuid(again), "%s", stableGuid(again).c_str());
        CHECK(stableGuid(first) != stableGuid("030063cd830400002157000000000000"), "another product");
        fs::remove(dir / "radio_mappings.json");
        std::FILE *f = std::fopen((dir / "radio_mappings.json").string().c_str(), "wb");
        std::fprintf(f, "{\"version\":1,\"preferred\":\"%s\",\"devices\":[{\"guid\":\"%s\",\"name\":\"old\",\"complete\":true,\"channels\":[]},"
                        "{\"guid\":\"%s\",\"name\":\"new\",\"complete\":true,\"channels\":[]}]}", first.c_str(), first.c_str(), again.c_str());
        std::fclose(f);
        InputManager im;
        im.setDataDir(dir.string());
        DeviceMapping m;
        CHECK(im.getMapping(stableGuid(first), m) && m.name == "new", "the newer setup stays");
        CHECK(im.preferredGuid() == stableGuid(again), "still the chosen radio");
    }
    testRadioSetup(dir.string());
    fs::remove_all(dir);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
