# nano ros

a lightweight firmware library, codegen tool, and host side agent

## usage
```bash
$ git clone --recurse-submodules <url this repo [https/ssh]>
```
or if already cloned and need submodules need updated
```bash
$ git submodule update --init --recursive
```


### ros.toml
ros.toml is the file where topics are defined that will be used on a board

an example of a ros.toml file is as follows.
```toml
[board]
name = "foo_board"
transport = "can"

[[topics]]
name = "imu_data"
topic_type = "publisher"
msg_type = "sensor_msgs/msg/Imu"
qos = "sensor_data" # if omitted, defaults to "default"

[[topics]]
name = "bit_sub"
topic_type = "subscriber"
msg_type = "std_msgs/msg/UInt8"

[[topics]]
name = "firmware_status"
topic_type = "publisher"
msg_type = "riptide_msgs2/msg/FirmwareStatus"
```

`qos` is optional and defaults to `"default"`. It picks the QoS profile the agent uses for the topic's ROS publisher/subscription:

| `qos` | profile |
|---|---|
| `default` | rclcpp default: reliable, volatile, keep last 10 |
| `sensor_data` | `rclcpp::SensorDataQoS`: best effort, volatile, keep last 5 |
| `reliable` | reliable, volatile, keep last 10 |
| `best_effort` | best effort, volatile, keep last 10 |
| `transient_local` | reliable, transient local (latched), keep last 1 |
| `system_default` | `rclcpp::SystemDefaultsQoS` |

the agent rejects a registration with an unknown QoS value by ACKing it with a nonzero status (see `nros_ack_status_t` in `common/include/protocol.h`).

nano_ros_codegen reads this file and supplies the user with the code they'll need to publish/subscribe and gives the firmware library code an array of structures to use.

#### checking it while you type
`nano_ros_codegen/ros.schema.json` describes ros.toml, so editors that use taplo (VS Code's Even Better TOML, Helix, Zed, ...) underline typos, unknown fields and bad values like `qos = "sensordata"` as you type, and complete field names. in this repo `.taplo.toml` applies it to every ros.toml. elsewhere (e.g. in titan_firmware), put this on the first line of your ros.toml:
```toml
#:schema https://raw.githubusercontent.com/osu-uwrt/nano_ros/master/nano_ros_codegen/ros.schema.json
```

### libnanoros

link libnanoros into your firmware and point `nano_ros_generate()` at your ros.toml (see [building libnanoros](#libnanoros-1)). the codegen runs as part of your build, so there's no separate step

then #include both "nano_ros.h" and "nano_ros_codegen.h". for each topic you get a C struct for its message type, plus `nros_publish_<name>()` for publishers and `nros_set_<name>_subscriber_cb()` for subscribers

#### connecting
the library connects and reconnects on its own: if the board resets, the agent restarts, or the link drops, it registers again by itself. just keep calling `nros_spin()`. give it a clock so it can tell when the agent has gone away:

```c
static uint32_t millis(void) { return to_ms_since_boot(get_absolute_time()); }

nros_set_clock(millis);
nros_set_connection_cb(on_connection); // optional, called with true / false
nros_init(&transport, true); // true: nros framing on a byte stream (serial), false: one frame per packet (CAN)
```

`nros_is_connected()` says where it's at, and publishes return false while disconnected. this works the same with either framing, and the agent keeps track of each board separately, so one board resetting doesn't disturb the others. without a clock it still registers whenever the agent asks, but it can't notice a lost agent
`nros_set_<name>_subscriber_cb()` expects a function pointer that takes as an argument a pointer to the type of the message for that topic and likewise, `nros_publish_<name>()` expects a pointer to the message type for that topic.

### codegen

you only need to run codegen by hand to look at its output. it accepts a path to a ros.toml file, the ros installation prefix, and a directory of custom .msg packages

for example,
```bash
$ ./nano_ros_codegen <path to ros.toml> --user-msgs <path to user msgs, i.e. riptide_core> --ros-prefix <path to ros prefix, i.e. /opt/ros/humble>
```

`--ros-prefix` defaults to the first entry of `AMENT_PREFIX_PATH`. generated files go in `generated/` next to the ros.toml unless you pass `--out-dir`. `--depfile <path>` also writes a Makefile-style list of every file codegen read, which is what the CMake integration uses

### nano_ros_agent
It is expected that all of the types a client plans on using are sourced and built on the host side where nano_ros_agent is running. The clients do not need any ros2 type support for message types since nano_ros_codegen parses message files and builds the serde.

To use the agent, you can run it from the command line as follows

For serial clients connected over USB

```bash
$ nano_ros_agent serial /dev/<name> [baud]      # baud defaults to 115200
```

For clients connected over CAN using CANmore
```bash
$ nano_ros_agent can <can interface i.e. can0>
```

run it with no arguments for the usage. ROS arguments go after `--ros-args` as usual. ctrl-c stops it

## building

### nano_ros_codegen
ensure rustc / cargo is installed on your machine and navigate to nano_ros_codegen

```bash
$ cd nano_ros_codegen
```
compile
```bash
$ cargo build
```
add the --release flag for a prod build

the binary resides in target/debug/nano_ros_codegen if you didn't compile with the --release flag

### libnanoros
note: for the time being, this is meant to be linked into a project inside of titan firmware via cmake

add libnanoros as a subdir, link it into your target, and call `nano_ros_generate()` on the same target. For example
```cmake
add_subdirectory(
    ${CMAKE_CURRENT_SOURCE_DIR}/<path to libnanoros root>
    ${CMAKE_CURRENT_BINARY_DIR}/libnanoros # only needed if outside current cmake tree
)

target_link_libraries(<target name> PUBLIC
    libnanoros
)

nano_ros_generate(<target name> ros.toml
    USER_MSGS <path to user msgs, i.e. riptide_core> # optional
    ROS_PREFIX /opt/ros/humble                        # optional, defaults to AMENT_PREFIX_PATH
)
```

this builds nano_ros_codegen from this repo with cargo (so it always matches libnanoros), runs it into the build directory, and compiles the generated code into the target. it reruns when ros.toml or any .msg file it uses changes. relative paths are relative to the CMakeLists.txt calling it

cargo needs to be on your PATH (it is in the nix dev shell). to use a prebuilt codegen instead, configure with `-DNANO_ROS_CODEGEN_EXECUTABLE=<path>`

### nano_ros_agent

ensure you got your ros business in order and navigate to nano_ros_agent
```bash
$ cd nano_ros_agent
```
compile
```bash
colcon build
```

for now, you're on your own soldier



