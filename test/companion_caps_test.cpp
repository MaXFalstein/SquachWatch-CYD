// The default companion profile: no -DCOMPANION_ESP32_S31, so the header
// must describe the Tab5's ESP32-C6. The S31 profile is companion_s31_test.cpp.
#include "test_util.h"
#include "radio_companion.h"

int main() {
    suite("Default companion is the ESP32-C6 on SDIO");
    ck("chip id", COMPANION_CHIP_ID == COMPANION_ID_ESP32_C6);
    ck("name", companion_chip_name(COMPANION_CHIP_ID)[0] == 'E' && COMPANION_CHIP_NAME[6] == 'C');
    ck("slave target", COMPANION_SLAVE_TARGET[0] == 'e' && COMPANION_SLAVE_TARGET[5] == 'c');
    ck("bus is SDIO", COMPANION_BUS == COMPANION_BUS_SDIO);
    ck("log tag stays c6", COMPANION_LOG_TAG[0] == 'c' && COMPANION_LOG_TAG[1] == '6');
    ck("C6 target is GA", COMPANION_SDK_GA == 1);

    suite("C6 capabilities: Wi-Fi 6 and promiscuous capture, nothing else");
    const uint16_t caps = (uint16_t)COMPANION_BUILD_CAPS;
    ck("wifi 6", (caps & COMPANION_CAP_WIFI6) != 0);
    ck("promiscuous capture", (caps & COMPANION_CAP_PROMISC) != 0);
    ck("no BLE 5.4", (caps & COMPANION_CAP_BLE_5_4) == 0);
    ck("no Bluetooth Classic", (caps & COMPANION_CAP_BT_CLASSIC) == 0);
    ck("BLE 5.4 silicon features stay empty", companion_ble54_silicon_features() == 0);
    ck("Classic silicon features stay empty", companion_classic_silicon_features() == 0);
    ck("BLE 5.4 hook is off", companion_ble54_hook() == COMPANION_HOOK_OFF);
    ck("Classic hook is off", companion_classic_hook() == COMPANION_HOOK_OFF);
    // The desk build has no WIFI_PROTOCOL_11AX, so the Wi-Fi 6 enable is a shim.
    // An ESP-IDF slave build defines the macro and reports ready instead.
    ck("wifi 6 hook is a shim without the protocol macro", companion_wifi6_hook() == COMPANION_HOOK_SHIM);

    suite("Hello trailer");
    ck("trailer sits after the old hello", COMPANION_HELLO_CAPS_OFF == 18);
    ck("trailer is 8 bytes", sizeof(companion_hello_caps_t) == 8);
    companion_hello_caps_t hello;
    companion_fill_hello_caps(&hello);
    ck("filled chip", hello.chip == COMPANION_ID_ESP32_C6);
    ck("filled bus", hello.bus == COMPANION_BUS_SDIO);
    ck("filled caps", hello.caps == caps);
    ck("filled hooks", hello.wifi6_hook == COMPANION_HOOK_SHIM
                       && hello.ble54_hook == COMPANION_HOOK_OFF
                       && hello.classic_hook == COMPANION_HOOK_OFF);
    ck("filled sdk flag", hello.sdk_ga == 1);

    suite("What a silent or a foreign slave may claim");
    const uint16_t all = (uint16_t)(COMPANION_CAP_WIFI6 | COMPANION_CAP_BLE_5_4
                                     | COMPANION_CAP_BT_CLASSIC | COMPANION_CAP_PROMISC);
    ck("no trailer: wifi 6 and promisc only",
       companion_effective_caps(0, all) == (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));
    ck("a trailer is masked by the C6 build",
       companion_effective_caps(1, all) == (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));
    ck("Classic stays off even if the slave says ready",
       companion_host_feature_hook(1, COMPANION_HOOK_READY, COMPANION_CAP_BT_CLASSIC) == COMPANION_HOOK_OFF);
    ck("BLE 5.4 stays off even if the slave says ready",
       companion_host_feature_hook(1, COMPANION_HOOK_READY, COMPANION_CAP_BLE_5_4) == COMPANION_HOOK_OFF);
    ck("wifi 6 with no trailer is a shim",
       companion_host_feature_hook(0, COMPANION_HOOK_READY, COMPANION_CAP_WIFI6) == COMPANION_HOOK_SHIM);
    ck("wifi 6 trusts a ready trailer",
       companion_host_feature_hook(1, COMPANION_HOOK_READY, COMPANION_CAP_WIFI6) == COMPANION_HOOK_READY);

    suite("The same rules with an S31 build profile passed in");
    ck("S31 silence still does not invent Classic",
       companion_effective_caps_for(all, 0, 0) == (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));
    ck("S31 trusts a full trailer",
       companion_effective_caps_for(all, 1, all) == all);
    ck("S31 drops a bit the slave did not send",
       companion_effective_caps_for(all, 1, (uint16_t)(COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC))
           == (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));

    return report();
}
