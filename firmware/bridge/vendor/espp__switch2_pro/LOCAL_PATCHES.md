# Changes to espp `switch2_pro` 1.6.0

From https://github.com/esp-cpp/espp (commit `b7410e89e91b1ea9f128982768beaf043d8aac93`), MIT, see `LICENSE`.
Changes are marked `LOCAL PATCH` in `src/switch2_pro.cpp`:

1. Input reports are kept at least 10 ms apart, whatever the connection interval.
2. Rumble writes are not logged.
3. Stored BLE bonds are not cleared at start when no console is paired (that also erased the Xbox pad's bond).
4. Each board reports its own serial number: the last 6 characters come from its Bluetooth address.
