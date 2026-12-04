# POTOMOTOR — BLDC Motor Control

POTOMOTOR is a brushless DC (BLDC) motor-control project developed as part of an **Advanced MCU semester project**. It includes AURIX and PIC project materials, with the main implementation targeting the **Infineon AURIX TC375** board.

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