# Custom ArduCopter Firmware — Upload Instructions

This folder contains a custom ArduCopter firmware image (`arducopter.apj`) intended to be uploaded using **Mission Planner**.

## 1. Firmware information

The supplied `.apj` image was inspected and contains the following identifying information:

| Property | Value |
|---|---|
| Firmware family | ArduCopter |
| Version string | `4.8.0-dev` |
| Build identifier | `a8248131` |
| Target board | CubeOrangePlus |
| Board ID | `1063` |
| Processor target | `STM32H757xx` |

The binary also contains strings/symbols associated with custom Herkulex-servo and morphing/rover functionality, including `AP_HerkulexServo` and `Copter::run_morph_rover`.

**Important:** These identifiers do not prove that every custom feature is complete, configured, or safe to operate. The `.apj` file does not include the original source code, wiring diagram, parameter file, or operating instructions.

## 2. Compatibility warning — check before flashing

This image targets **CubeOrangePlus**, not the regular **Cube Orange**.

- Cube OrangePlus: board ID `1063` (this firmware's target).
- Cube Orange: a different hardware target.

**Do not force this firmware onto a Cube Orange or any other unsupported controller.** Mission Planner may reject an incompatible image. If it does, stop; do not bypass the compatibility check.

Before proceeding, read the exact model printed on your flight-controller carrier board and verify that it is CubeOrangePlus. If you cannot confirm the model, do not flash this image until the hardware target is verified.

## 3. What you need

- A Windows computer with a supported version of **Mission Planner** installed.
- The flight controller and a reliable USB data cable.
- The supplied `arducopter.apj` file.
- A stable power arrangement recommended for your flight controller.
- A copy of any existing parameter settings and the current firmware file, if available.

For the first flash and configuration, remove propellers and disconnect or make safe any actuators that could move unexpectedly. Keep the vehicle restrained and clear of people.

## 4. Back up the existing setup

1. Connect the flight controller to Mission Planner.
2. Wait for Mission Planner to connect.
3. Open **CONFIG/TUNING → Full Parameter List** (the exact menu wording may vary by Mission Planner version).
4. Use **Save to file** to save the current parameters.
5. Keep this backup somewhere safe, with the controller model and date in the filename.
6. Record the current firmware version and any custom settings.

A parameter backup is not a complete firmware backup and may not restore every setting after a firmware change. Keep a known-good firmware image available.

## 5. Upload the custom `.apj` firmware

1. Remove propellers. Ensure motors and morphing actuators cannot start or move unexpectedly.
2. Disconnect the flight controller from Mission Planner.
3. Reconnect it by USB if necessary.
4. In Mission Planner, open **SETUP → Install Firmware**. Menu names can differ slightly between versions.
5. Choose **Load Custom Firmware** (usually the button with a folder/file icon).
6. Browse to the supplied `arducopter.apj` file and select it.
7. Read the displayed firmware/board information carefully.
8. Proceed only if Mission Planner identifies the target as compatible with your confirmed **CubeOrangePlus** hardware.
9. Allow the upload to finish. Do not unplug the USB cable, switch off the controller, or interrupt the process.
10. Wait for the controller to reboot. Reconnect Mission Planner and confirm that it communicates with the flight controller.

If Mission Planner reports a board-ID mismatch, upload failure, or boot problem, stop and investigate. Do not force the flash or repeatedly retry with an image for a different board.

## 6. After flashing — do not fly yet

A successful flash only means the firmware was written. It does **not** mean the vehicle is configured or safe to operate.

Before connecting motors or actuators for functional testing:

1. Confirm the firmware version and board identity in Mission Planner.
2. Check for pre-arm errors and review all parameters.
3. Verify accelerometer/compass and radio calibration as appropriate for the airframe.
4. Check flight modes, arming behavior, failsafes, and motor output mapping.
5. Identify the custom Herkulex parameters and serial-port assignments from the firmware's source code or its accompanying documentation. Do not guess parameter names, servo IDs, baud rates, or wiring.
6. Verify the Herkulex power supply, bus wiring, servo IDs, direction, travel limits, and emergency stop independently, with the mechanism unloaded or safely disconnected.
7. Test each morphing arm separately with propellers removed and the vehicle secured.
8. Confirm that the firmware's aerial/rover interlocks behave as intended.
9. Perform any first motor tests only in a controlled test area, following ArduPilot safety guidance.

**Do not attempt flight or autonomous operation until the custom firmware's source, configuration, actuator mapping, and safety behavior have been reviewed and tested.**

## 7. Troubleshooting

### Mission Planner rejects the `.apj` file
- Recheck the flight-controller model.
- This image is for CubeOrangePlus (board ID `1063`).
- Do not bypass a board compatibility check.

### Upload does not complete
- Check the USB data cable and USB connection.
- Ensure no other ground-station application is using the serial port.
- Follow Mission Planner's on-screen error message.
- Do not disconnect power during an active flash.

### Firmware uploads but Mission Planner will not connect
- Wait for the board to finish rebooting.
- Reconnect the USB cable and select the correct serial port.
- Check whether the board is booting normally.
- If it does not boot, use the board manufacturer's documented recovery procedure and a firmware image verified for the exact hardware.

### Custom morphing or Herkulex features are not visible
- The feature names found in the binary do not establish the exact parameter names or user interface.
- Obtain the matching source repository, parameter metadata, wiring details, and configuration instructions.
- Do not guess serial-port settings or servo IDs.

## 8. Important limitations

- This is a development build (`4.8.0-dev`), not a release build.
- The firmware's source repository and exact source revision have not been independently verified from the `.apj` alone.
- The binary contains indications of custom Herkulex and morphing/rover code, but this README does not certify that those functions work correctly.
- No flight-safety certification or successful hardware test is implied.
- Keep the original firmware and parameter backup so you can recover if needed.

## 9. Useful references

- Mission Planner documentation: https://ardupilot.org/planner/
- ArduPilot firmware documentation: https://ardupilot.org/copter/
- ArduPilot custom firmware/build documentation: https://ardupilot.org/dev/docs/building-the-code.html

---

**Flash only after confirming the flight-controller model. This file targets CubeOrangePlus; it must not be treated as a universal Cube firmware image.**
