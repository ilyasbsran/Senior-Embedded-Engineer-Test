## 1. Companion Application Architecture (OO & SOLID)

- **Connection and Protocol:** First, select which peripheral will be used to send data to the companion tool. A shared communication protocol is used between both sides (the existing `protocol.h` already handles this). The `read` and `write` function pointers inside `comm` are bound to this peripheral to establish communication.
- **UI Design and Screens:** Build a simple UI suitable for the selected tool, split into 3 separate screens:
  - **Logging and Command Screen:** Displays TX/RX data in hex, decimal, and parsed human-readable formats; allows sending desired data/commands back to the device.
  - **Live Telemetry Plot Screen:** Plots incoming data in real time.
  - **Test Screen:** Runs predefined test cases and tracks pass/fail results.
- **Separation of Layers:** Keep the peripheral connection, protocol handling, and UI screens as separate layers/modules so that changing one does not break the others.

## 2. Vertical Troubleshooting Scenario

**Hardware / Electronics**
I check the signals with an oscilloscope at both the peripheral's transmit (TX) point and the companion application's receive (RX) point. First, I send a known payload from the device and verify at both points whether the data is completely intact and whether the CRC matches. If both data and CRC are valid at these points, I focus on the companion application side; if the CRC gets corrupted along the line, I investigate line conditions, and if it is already wrong coming out of the transmitting device, I focus on the device firmware.

**Communications**
I build a test algorithm that sends specific messages and verifies the expected responses, while also replying with predefined responses when specific messages arrive. Through this test flow, I try to identify exactly when, during which message, or under what conditions communication faults and CRC errors occur.

**Firmware / Application**
I log the execution flow over ITM or UART; however, since logging can sometimes hide bugs due to timing effects, I also set breakpoints and monitor critical variables live to observe how the code behaves. By reproducing known test cases and waiting for the system to hit the fault, I directly track real-time changes in both the control flow and the data packets.

## 3. Trade-Offs & Next Steps

**2-Hour Scope & Protocol Improvements:** I fixed the existing bugs in the protocol to get the system working within the time limit. For production, I would make the communication protocol resilient so it does not drop packets, back up incoming data before discarding anything, and check the payload for a new start-of-frame (`SOF`) before discarding a corrupted packet so valid data is not missed.

**Concurrency & Shared Library Safety:** If any library is accessed from multiple contexts (e.g., main loop and ISR), I would add proper synchronization safeguards (such as critical sections, mutexes, or ring buffers) to prevent data corruption.

**Separating Fan Control (Modularity):** While `thermal_controller` currently meets the required behavior, I would move fan control into a separate, standalone module/library and call it from `thermal_controller` to improve modularity and testability.

**Fault Handling & Logging:** I would design the fault states more carefully, record every fault occurrence, and implement a proper logging mechanism.

**Watchdog & Fail-Safe Behavior:** I would add a watchdog timer to recover from unexpected hangs and drive the fan to a safe default state (e.g., 100% on) during critical faults.

**Persistent Settings & Configuration Protection:** I would save critical settings like setpoints with a checksum/CRC so they are not lost on power loss or loaded with corrupted data.

**Static Analysis & MISRA Rules:** Before shipping to production, I would run static analysis tools and check against MISRA guidelines to catch memory issues, risky type conversions, and potential undefined behavior early.