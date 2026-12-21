import os
import shutil
import rclpy
import rclpy.node
import subprocess
import signal
import time
from ament_index_python import get_package_share_path
from unity_sim.util import find_unity_version


def host_exec_prefix() -> list[str]:
    # Command that runs its arguments on the host: distrobox-host-exec in
    # Distrobox, $HOST_EXEC in other containers, nothing on a native install.
    if "DISTROBOX_HOST_HOME" in os.environ:
        return ["distrobox-host-exec"]
    return os.environ.get("HOST_EXEC", "").split()


def host_home() -> str:
    return (
        os.environ.get("DISTROBOX_HOST_HOME")
        or os.environ.get("HOST_HOME")
        or os.environ["HOME"]
    )


def run_and_get_output(cmd: str) -> tuple[int, str, str]:
    proc = subprocess.run(
        host_exec_prefix() + cmd.split(),
        capture_output=True,
        text=True,
    )
    return proc.returncode, proc.stdout, proc.stderr

class UnitySim(rclpy.node.Node):
    def __init__(self):
        super().__init__("unity_sim")
        self.declare_parameter("scene", "ERC2023")

        # Find paths.
        project_dir = str(get_package_share_path("unity_sim") / "unity_project")
        self.running_in_distrobox = "DISTROBOX_HOST_HOME" in os.environ
        self.host_exec = host_exec_prefix()
        home = host_home()

        # Build the native plugin if it is missing or older than its source.
        plugin_asset_path = f"{project_dir}/unity_sim/Assets/Simulation/RealSense/UnityRSPublisherPlugin.so"
        native_plugin_dir = os.path.abspath(project_dir + "/unity_rs_publisher_plugin")
        if not os.path.exists(plugin_asset_path) or os.path.getmtime(
            plugin_asset_path
        ) < os.path.getmtime(f"{native_plugin_dir}/main.cpp"):
            self.get_logger().info("Native plugin not found or outdated. Building it now...")

            # Build unity_rs_publisher_plugin using CMake: on the host in
            # Distrobox, else locally, so that Docker users need no compiler
            # on the host. Unity loads it with the host's libstdc++: a build
            # in the Ubuntu 24.04 image needs GCC 12's (GLIBCXX_3.4.30), which
            # Ubuntu 22.04+ and Debian 12+ have (see main.cpp).
            cmd_prefix = ["distrobox-host-exec"] if self.running_in_distrobox else []

            native_plugin_build_dir = native_plugin_dir + "/build"
            os.makedirs(native_plugin_build_dir, exist_ok=True)

            proc = subprocess.run(
                cmd_prefix
                + [
                    "cmake",
                    "-B",
                    native_plugin_build_dir,
                    "-S",
                    native_plugin_dir,
                    "-DCMAKE_BUILD_TYPE=Release",
                ],
                capture_output=True,
                text=True,
            )
            if proc.returncode != 0:
                self.get_logger().error(
                    f"Failed to configure CMake for unity_rs_publisher_plugin.\n\n===STDOUT===\n{proc.stdout}\n===STDERR===\n{proc.stderr}\n===EXIT CODE===\n{proc.returncode}\n"
                )
                raise RuntimeError(
                    "Failed to configure CMake for unity_rs_publisher_plugin."
                )

            proc = subprocess.run(
                cmd_prefix
                + ["cmake", "--build", native_plugin_build_dir, "--config Release"],
                capture_output=True,
                text=True,
            )
            if proc.returncode != 0:
                self.get_logger().error(
                    f"Failed to build unity_rs_publisher_plugin.\n\n===STDOUT===\n{proc.stdout}\n===STDERR===\n{proc.stderr}\n===EXIT CODE===\n{proc.returncode}\n"
                )
                raise RuntimeError("Failed to build unity_rs_publisher_plugin.")

            shutil.copy(
                f"{native_plugin_build_dir}/libUnityRSPublisherPlugin.so",
                plugin_asset_path,
            )

        # Find Unity installation in ~/Unity/Hub/Editor/<version>.
        version = find_unity_version(project_dir)
        unity_dir = os.path.join(home, "Unity/Hub/Editor", version)
        if subprocess.run(self.host_exec + ["test", "-d", unity_dir]).returncode != 0:
            raise RuntimeError(
                f"Failed to find Unity {version} at {unity_dir}.\nPlease install it on the host using Unity Hub.\nSee: https://unity.com/releases/editor/archive"
            )

        # Find the scene to run.
        scene = self.get_parameter("scene").get_parameter_value().string_value
        scene_path = os.path.normpath(
            f"{project_dir}/unity_sim/Assets/Simulation/Scenes/{scene}.unity"
        )

        # Prepare commands to run and kill Unity.
        # run_cmd_unity = (
        #     os.path.join(unity_dir, "Editor/Unity") + " -force-glcore -openfile " + scene_path
        # )
        # ^ Force GL Core is required for newer Unity versions to avoid multi-camera screen flicker.
        run_cmd_unity = self.host_exec + [
            os.path.join(unity_dir, "Editor/Unity"),
            "-openfile",
            scene_path,
        ]
        self.kill_cmd = " ".join(
            self.host_exec + ["pkill -9 -f unity_sim/unity_project > /dev/null 2>&1"]
        )

        # Unity needs Unity Hub and its Licensing Client in the interactive user session.
        hub_args = self.host_exec + ["unityhub"]

        retcode, stdout, _ = run_and_get_output("ps aux")
        if retcode == 0 and "unityhub" not in stdout:
            subprocess.Popen(
                hub_args,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                stdin=subprocess.DEVNULL,
                preexec_fn=os.setsid,
            )

        for _ in range(40):
            retcode, stdout, _ = run_and_get_output("ps aux")
            if retcode == 0 and "Unity.Licensing.Client" in stdout:
                break
            time.sleep(0.25)
        else:
            self.get_logger().warning(
                "Unity Hub did not report a Licensing Client process; Unity may fail to start"
            )

        time.sleep(3)

        # Run Unity in background.
        self.get_logger().info(f"Running Unity with command: {' '.join(run_cmd_unity)}")
        self.process = subprocess.Popen(
            run_cmd_unity,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )

        self.terminating = False
        self.timer = self.create_timer(0.1, self.timer_callback)
        signal.signal(signal.SIGINT, self.sigint_handler)

    def sigint_handler(self, sig, frame):
        self.terminating = True

    def timer_callback(self):
        if self.terminating:
            self.get_logger().info("Shutting down Unity:\n" + self.kill_cmd)
            os.system(self.kill_cmd)
            raise KeyboardInterrupt
        elif self.process.poll() is not None:
            self.get_logger().info("Unity has exited.")
            raise KeyboardInterrupt


def main():
    try:
        rclpy.init()
        node = UnitySim()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except KeyboardInterrupt:
        pass
