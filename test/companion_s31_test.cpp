// The ESP32-S31 companion profile. Built with -DCOMPANION_ESP32_S31=1.
// The default (C6) profile is companion_caps_test.cpp, so a flag that
// leaked into every test would fail that one.
#include "test_util.h"
#include "radio_companion.h"

int main() {
    suite("S31 companion selection");
    ck("chip id", COMPANION_CHIP_ID == COMPANION_ID_ESP32_S31);
    ck("name", COMPANION_CHIP_NAME[6] == 'S' && COMPANION_CHIP_NAME[7] == '3');
    ck("slave target esp32s31", COMPANION_SLAVE_TARGET[5] == 's' && COMPANION_SLAVE_TARGET[6] == '3');
    ck("bus is SPI, not SDIO", COMPANION_BUS == COMPANION_BUS_SPI && COMPANION_BUS != COMPANION_BUS_SDIO);
    ck("bus name", companion_bus_name(COMPANION_BUS)[0] == 'S');
    ck("log tag", COMPANION_LOG_TAG[0] == 's');
    ck("target is not GA in this tree", COMPANION_SDK_GA == 0);

    suite("Silicon capabilities, host hooks still shims");
    const uint16_t caps = (uint16_t)COMPANION_BUILD_CAPS;
    ck("wifi 6", (caps & COMPANION_CAP_WIFI6) != 0);
    ck("promiscuous capture", (caps & COMPANION_CAP_PROMISC) != 0);
    ck("BLE 5.4", (caps & COMPANION_CAP_BLE_5_4) != 0);
    ck("Bluetooth Classic", (caps & COMPANION_CAP_BT_CLASSIC) != 0);
    ck("BLE 5.4 hook is a shim", companion_ble54_hook() == COMPANION_HOOK_SHIM);
    ck("Classic hook is a shim", companion_classic_hook() == COMPANION_HOOK_SHIM);
    ck("wifi 6 hook is a shim without WIFI_PROTOCOL_11AX", companion_wifi6_hook() == COMPANION_HOOK_SHIM);
    ck("host claims no BLE 5.4 feature", COMPANION_BLE54_HOST_FEATURES == 0);
    ck("host claims no Classic feature", COMPANION_BT_CLASSIC_HOST_FEATURES == 0);
    const uint32_t ble = companion_ble54_silicon_features();
    ck("silicon lists PAwR", (ble & COMPANION_BLE54_PAWR) != 0);
    ck("silicon lists encrypted advertising", (ble & COMPANION_BLE54_ENC_ADV) != 0);
    ck("silicon lists subrating", (ble & COMPANION_BLE54_SUBRATE) != 0);
    ck("silicon lists power control", (ble & COMPANION_BLE54_PWR_CTRL) != 0);
    ck("silicon lists LE Audio", (ble & COMPANION_BLE54_LE_AUDIO) != 0);
    ck("silicon lists direction finding", (ble & COMPANION_BLE54_DIRECTION) != 0);
    const uint32_t classic = companion_classic_silicon_features();
    ck("silicon lists ACL", (classic & COMPANION_BT_CLASSIC_ACL) != 0);
    ck("silicon lists SCO", (classic & COMPANION_BT_CLASSIC_SCO) != 0);
    ck("silicon lists SSP", (classic & COMPANION_BT_CLASSIC_SSP) != 0);

    suite("Hello trailer and effective caps");
    companion_hello_caps_t hello;
    companion_fill_hello_caps(&hello);
    ck("trailer chip", hello.chip == COMPANION_ID_ESP32_S31);
    ck("trailer bus", hello.bus == COMPANION_BUS_SPI);
    ck("trailer caps", hello.caps == caps);
    ck("trailer hooks", hello.wifi6_hook == COMPANION_HOOK_SHIM
                        && hello.ble54_hook == COMPANION_HOOK_SHIM
                        && hello.classic_hook == COMPANION_HOOK_SHIM);
    ck("trailer says the SDK is not GA", hello.sdk_ga == 0);
    ck("no trailer: no Classic and no BLE 5.4",
       (companion_effective_caps(0, caps) & (COMPANION_CAP_BLE_5_4 | COMPANION_CAP_BT_CLASSIC)) == 0);
    ck("no trailer: wifi 6 and promisc remain",
       companion_effective_caps(0, 0) == (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));
    ck("a full trailer is kept", companion_effective_caps(1, caps) == caps);
    ck("Classic with no trailer is a shim",
       companion_host_feature_hook(0, COMPANION_HOOK_OFF, COMPANION_CAP_BT_CLASSIC) == COMPANION_HOOK_SHIM);
    ck("Classic the slave says it lacks is off",
       companion_host_feature_hook(1, COMPANION_HOOK_OFF, COMPANION_CAP_BT_CLASSIC) == COMPANION_HOOK_OFF);
    ck("BLE 5.4 the slave shimmed stays a shim",
       companion_host_feature_hook(1, COMPANION_HOOK_SHIM, COMPANION_CAP_BLE_5_4) == COMPANION_HOOK_SHIM);

    suite("SPI pins are the S31 test board, not the Tab5 C6");
    ck("clk", COMPANION_S31_PIN_SCLK == 6);
    ck("mosi", COMPANION_S31_PIN_MOSI == 2);
    ck("miso", COMPANION_S31_PIN_MISO == 22);
    ck("cs", COMPANION_S31_PIN_CS == 4);
    ck("handshake", COMPANION_S31_PIN_HANDSHAKE == 21);
    ck("data ready", COMPANION_S31_PIN_DATA_READY == 5);
    ck("reset", COMPANION_S31_PIN_RESET == 3);
    ck("not the Tab5 SDIO clock pin", COMPANION_S31_PIN_SCLK != 12);

    return report();
}
