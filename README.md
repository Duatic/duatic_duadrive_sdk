# duatic_duadrive_sdk
[![Humble](https://github.com/Duatic/duatic_duadrive_sdk/raw/badges/humble.svg)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Jazzy](https://github.com/Duatic/duatic_duadrive_sdk/raw/badges/jazzy.svg)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Kilted](https://github.com/Duatic/duatic_duadrive_sdk/raw/badges/kilted.svg)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Lyrical](https://github.com/Duatic/duatic_duadrive_sdk/raw/badges/lyrical.svg)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Rolling](https://github.com/Duatic/duatic_duadrive_sdk/raw/badges/rolling.svg)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)

This repository contains the C++20 based SDK for the [Duatic](https://duatic.com) DuaDrive. A high performance robotic actuator.

# License

The contents are licensed under the BSD-3-Clause  [license](LICENSE).\
Images in this repository are to be licensed separately if you want to use them for any other usecase than forking this repository. Please open an issue in order to get in touch with us.
3D models may only be used for the sole purpose of operating a robotics stack. It is explicitly not allowed to use them for reproduction of any parts.

# Dependencies

All dependencies with their corresponding version are listed in the [repos.list](./repos.list).

| Name | Description | License
| ---  | --- | --- |
| [duatic_ecat_interface](https://github.com/Duatic/duatic_ecat_interface) | Ethercat wrapper library around multiple vendor library - this will pull in the corresponding vendor library as dependency | BSD-3-Clause |
| [duatic_message_logger](https://github.com/Duatic/duatic_message_logger) | Logging library which allows logging with and without ROS2 | BSD-3-Clause |

# Usage

For more detailed information please refer to the Duatic [documentation](https://docs.duatic.com)

## Drive backends

Include `duatic_duadrive_sdk/v1/duadrive.hpp` - it collects everything a consumer needs (interfaces, the shipped
implementations and all types used by them). Write application code against `duatic::duadrive_sdk::v1::DuaDriveBase`
and pick the implementation where the drive is constructed:

| Class | Description |
| --- | --- |
| `DuaDriveBase` | Abstract drive: cyclic `sync_read()`/`stage_command()`/`sync_write()`, FSM handling and `configuration_interface()` |
| `DuaDriveReal` | A real drive on an EtherCAT bus |
| `DuaDriveMock` | Minimal mock without hardware: requested FSM states are reached instantly and staged setpoints are mirrored into the `*_commanded` reading fields. It is not a drive model. |

The interfaces (`v1/duadrive_base.hpp`, `v1/duadrive_configuration_interface_base.hpp`) live directly in `v1/`; the
implementations live in `v1/detail/`. Implementations of `DuaDriveBase` outside the SDK only need the interface headers.

Other implementations (e.g. a simulation) derive from `DuaDriveBase` as well and decode staged commands with
`visit_command()` / `command_cast()`. The configuration interface follows the same scheme
(`DuaDriveConfigurationInterfaceBase` / `...Real` / `...Mock`).

`DuaDrive` and `DuaDriveConfigurationInterface` are deprecated aliases of `DuaDriveReal` and
`DuaDriveConfigurationInterfaceReal`.

# Contributing

Please see the [Contributing guide](./CONTRIBUTING.md)

---

EtherCAT® is a registered trademark and patented technology, licensed by Beckhoff Automation GmbH, Germany.
