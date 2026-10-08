# duatic_duadrive_sdk
[![Jazzy](https://img.shields.io/endpoint?url=https://gist.githubusercontent.com/mbloechli/e3057c0faad0d70f96f497c5b8612cf9/raw/duatic_duadrive_sdk-jazzy.json)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Kilted](https://img.shields.io/endpoint?url=https://gist.githubusercontent.com/mbloechli/e3057c0faad0d70f96f497c5b8612cf9/raw/duatic_duadrive_sdk-kilted.json)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Lyrical](https://img.shields.io/endpoint?url=https://gist.githubusercontent.com/mbloechli/e3057c0faad0d70f96f497c5b8612cf9/raw/duatic_duadrive_sdk-lyrical.json)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)
[![Rolling](https://img.shields.io/endpoint?url=https://gist.githubusercontent.com/mbloechli/e3057c0faad0d70f96f497c5b8612cf9/raw/duatic_duadrive_sdk-rolling.json)](https://github.com/Duatic/duatic_duadrive_sdk/actions/workflows/ci.yml)

This repository contains the C++20 based SDK for the [Duatic](https://duatic.com) DuaDrive. A high performance robotic actuator.

# License

The contents are licensed under the BSD-3-Clause  [license](LICENSE).\
Images in this repository are to be licensed separately if you want to use them for any other usecase than forking this repository. Please open an issue in order to get in touch with us.
3D models may only be used for the sole purpose of operating a robotics stack. It is explicitly not allowed to use them for reproduction of any parts.

# Dependencies

All dependencies with their corresponding version are listed in the [repos.list](./repos.list).

| Name | Description | License
| ---  | --- | --- |
| [duatic_ethercat_interface](https://github.com/Duatic/duatic_ethercat_interface) | Ethercat wrapper library around multiple vendor library - this will pull in the corresponding vendor library as dependency | BSD-3-Clause |
| [duatic_message_logger](https://github.com/Duatic/duatic_message_logger) | Logging library which allows logging with and without ROS2 | BSD-3-Clause |

# Usage

For more detailed information please refer to the Duatic [documentation](https://docs.duatic.com)

# Contributing

Please see the [Contributing guide](./CONTRIBUTING.md)
