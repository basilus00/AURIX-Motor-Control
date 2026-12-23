# POTOMOTOR — BLDC Motor Control

POTOMOTOR is a brushless DC (BLDC) motor-control project developed as part of an **Advanced MCU semester project**. It includes AURIX and PIC project materials, with the main implementation targeting the **Infineon AURIX TC375** board.

## Current development version: FOC (v2.0 in development)

The newest AURIX firmware iteration is adding **Field-Oriented Control (FOC)** for a permanent-magnet synchronous motor (PMSM). FOC controls the motor's stator-current vector, separating flux-producing current from torque-producing current. Compared with six-step BLDC commutation, this gives a more precise way to regulate torque and speed across the electrical cycle. The v2.0 work is still under development on the `foc-v2.0` branch; it is not a released or validated firmware version.

### FOC control flow

```text
Startup -> current-sensor offset calibration -> IDLE -> rotor ALIGN -> RUN
                                                           |        |
                                                           +-- fault -> FAULT

RUN, every 20 kHz PWM cycle:
encoder + phase-current/DC-bus samples
  -> Clarke/Park transforms (Ia/Ib -> Id/Iq)
  -> d/q current PI controllers
  -> inverse Park transform
  -> SVPWM duty calculation
  -> complementary three-phase PWM update

RUN, every 1 kHz: encoder speed estimate -> optional speed PI -> Iq reference
```

The rotor alignment stage ramps d-axis current to establish the encoder's electrical zero without an index pulse. In the run stage, the inner current loops regulate Id and Iq; the optional slower speed loop adjusts the Iq (torque) reference. In the current source, torque mode is selected by default (`FOC_MODE_SPEED = 0`), with the speed loop available by changing that setting.

### What the current implementation includes

The FOC prototype is in `AURIX_BLDC_control/Cpu0_Main.c` and is configured for the AURIX TC375 using the iLLD:

- GTM ATOM complementary PWM outputs at 20 kHz, with configured dead time and centre-aligned SVPWM.
- GPT12 incremental-encoder feedback, configured for 1000 lines with four-fold decoding; the electrical angle uses a configured four pole pairs.
- EVADC sampling of two phase currents and DC-bus voltage; the third phase current is reconstructed as `Ic = -Ia - Ib`. Current-sensor offsets are averaged over 1024 startup samples.
- PI current control with output limiting and conditional-integration anti-windup, plus optional d/q decoupling and back-EMF feed-forward.
- A state machine for calibration, idle, alignment, run, and latched fault handling. Software checks include current and DC-bus limits, ADC timeout, alignment timeout, encoder stall, and ISR overrun.

**Bring-up status and hardware requirements:** the FOC source explicitly has not been compiled or run. Motor parameters, pin mappings, iLLD API settings, encoder wiring, PWM/dead-time behavior, and ADC scaling must be checked against the actual board and motor before testing. The existing AURIX schematic does not show phase-current sensing or DC-bus voltage sensing; suitable shunts/current-sense amplifiers and a voltage divider are needed for the configured measurements. Watchdog disabling and other development settings in the source must also be reviewed before hardware operation. Do not treat this prototype as validated motor-control firmware.

### FOC schematic

Add the FOC schematic photo at `images/foc-schematic.png` to display it here.

![AURIX FOC schematic](images/foc-schematic.png)

## Repository structure

| Folder | Contents |
| --- | --- |
| `AURIX_BLDC_control/` | The team’s AURIX TC375 implementation and control logic, including ADS project files, CPU0/CPU1/CPU2 source files, configurations, libraries, linker scripts, and the POTOMOTOR TASKING launch configuration. |
| `MotorControl_AURIX_V2/` | A modified schematic for the AURIX implementation, along with BLDC reference code provided by the professor. |
| `MotorControl_PIC_V1/` | The PIC motor-control project. `Code/` contains PIC source and firmware files; `Schematic/` contains Proteus project files and a schematic PDF. |

## Build the AURIX project

### Requirements

- **AURIX Development Studio (ADS) v1.10.36**
- **TASKING TriCore** toolchain support configured in ADS

### Import and build

1. Clone or download this repository.
2. In ADS, select **File → Import → General → Existing Projects into Workspace**.
3. Choose this repository as the project root, select **POTOMOTOR** from `AURIX_BLDC_control/`, and finish importing.
4. In Project Explorer, right-click **POTOMOTOR** and choose **Build Configurations → Set Active → TriCore Debug (TASKING)**.
5. Select **Project → Build Project**.

The build generates local TASKING output. Generated build files are not tracked; the project source, configurations, libraries, linker scripts, and ADS project files remain tracked.

## Firmware download

The compiled `POTOMOTOR.hex` firmware will be attached to the [v0.1.0 GitHub Release](https://github.com/basilus00/AURIX-Motor-Control/releases/tag/v0.1.0) after Task 4 is completed. The release has not been published yet.

## Project team

**Project developers**
- [@basilus00](https://github.com/basilus00)
- [@kechicheimen92-boop](https://github.com/kechicheimen92-boop)

**Supervisors**
- [@Marwen-Brini](https://github.com/Marwen-Brini)
- [@iheb-brini](https://github.com/iheb-brini)
- [@arwa204](https://github.com/arwa204)

## Project images

Add the following image files under a root-level `images/` folder to display them here.

### PIC Proteus schematic

![PIC motor-control Proteus schematic](images/pic-proteus-schematic.png)

### AURIX Proteus schematic

![AURIX motor-control Proteus schematic](images/aurix-proteus-schematic.png)

### AURIX PCB

![AURIX motor-control PCB](images/aurix-pcb.png)
