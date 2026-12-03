{
  description = "nano_ros development environment (from the shared UWRT Nix setup)";

  # TODO: switch to the team's repo when uwrt_nix moves there
  inputs.uwrt.url = "github:atk422/uwrt_nix";
  # mercury_msgs, at the commit mercury_release pins, so the agent can carry the Mercury boards' topics too
  inputs.mercury-common = {
    url = "github:osu-uwrt/mercury_common/4e9244e35bf9f14512d460b408b60fbfc0913c05";
    flake = false;
  };

  outputs =
    { uwrt, mercury-common, ... }:
    {
      devShells = uwrt.lib.forAllSystems (
        pkgs:
        let
          system = pkgs.stdenv.hostPlatform.system;
          ros = pkgs.rosPackages.humble;

          mercury-msgs = ros.buildRosPackage {
            pname = "ros-humble-mercury-msgs";
            version = "0-unstable-${builtins.substring 0 8 mercury-common.rev}";
            src = "${mercury-common}/mercury_msgs";
            buildType = "ament_cmake";
            nativeBuildInputs = [
              ros.ament-cmake
              ros.rosidl-default-generators
            ];
            propagatedBuildInputs = [
              ros.rosidl-default-runtime
              ros.geometry-msgs
              ros.action-msgs
              ros.std-msgs
            ];
            cmakeFlags = [ "-DBUILD_TESTING=OFF" ];
          };
        in
        {
          # Firmware tools for libnanoros and the codegen (Rust), plus ROS 2 with the riptide and mercury messages
          # and colcon for the agent
          default = pkgs.mkShell {
            inputsFrom = [ uwrt.devShells.${system}.firmware ];

            # Not inputsFrom uwrt's `ros` shell: its buildEnv leaves out ament_cmake_core, which
            # ament_cmake needs at configure time, so `colcon build` fails in find_package(). List
            # it explicitly, like uwrt's `autonomy` shell does.
            packages = [
              (pkgs.rosPackages.humble.buildEnv {
                paths = with pkgs.rosPackages.humble; [
                  ros-core
                  ament-cmake-core
                  pkgs.uwrt.riptide-msgs
                  mercury-msgs
                ];
              })
              pkgs.colcon
            ];

            # inputsFrom brings the packages but not the environment variables
            inherit (uwrt.devShells.${system}.firmware)
              PICO_SDK_PATH
              PICO_TOOLCHAIN_PATH
              CMAKE_POLICY_VERSION_MINIMUM
              MICRO_ROS_LIB_DIR
              ;
          };
        }
      );
    };
}
