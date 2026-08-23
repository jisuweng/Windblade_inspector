#!/usr/bin/env python3
"""Run isolated WTBInspector simulation trials and produce bag-backed results."""

import argparse
import csv
import datetime
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
import re

import yaml


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WORKSPACE = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
DEFAULT_CONFIG = os.path.join(WORKSPACE, "config", "auto_simulation.yaml")
ANGLE_SETTER = os.path.join(SCRIPT_DIR, "set_fan_angle.py")
ANALYZER = os.path.join(SCRIPT_DIR, "analyze_simulation_bag.py")
TAKEOFF_SCRIPT = os.path.join(
    WORKSPACE, "shfiles", "wind", "0.一键起飞接管.sh")


class TrialError(RuntimeError):
    def __init__(self, classification, message):
        super().__init__(message)
        self.classification = classification


STARTUP_RETRY_CLASSIFICATIONS = frozenset((
    "FAIL_READINESS_TIMEOUT",
    "FAIL_PROCESS_EXIT",
    "FAIL_STARTUP_TIMEOUT",
    "FAIL_TAKEOFF",
    "FAIL_TAKEOFF_REQUEST",
))


class ManagedProcess:
    def __init__(self, name, command, log_path, environment):
        self.name = str(name)
        self.command = [str(item) for item in command]
        self.log_path = log_path
        self._stream = open(log_path, "w", encoding="utf-8", buffering=1)
        self.process = subprocess.Popen(
            self.command,
            cwd=WORKSPACE,
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=self._stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def poll(self):
        return self.process.poll()

    def stop(self, timeout, first_signal=signal.SIGINT):
        if self.process.poll() is None:
            try:
                os.killpg(self.process.pid, first_signal)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=max(0.1, timeout))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.process.wait(timeout=3.0)
        self._stream.flush()
        self._stream.close()


def load_config(path):
    with open(path, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("configuration root must be a mapping")
    if int(config.get("schema_version", 0)) != 1:
        raise ValueError("unsupported or missing schema_version")
    angles = config.get("angles")
    if not isinstance(angles, list) or not angles:
        raise ValueError("angles must be a non-empty list")
    if int(config.get("repeats", 0)) < 1:
        raise ValueError("repeats must be positive")
    if int(config.get("startup_retries", 1)) < 0:
        raise ValueError("startup_retries must be non-negative")
    if config.get("success_mode") not in (
            "stop_and_hold", "inspection_only", "full_pipeline"):
        raise ValueError(
            "success_mode must be stop_and_hold, inspection_only or full_pipeline")
    if not config.get("record_topics"):
        raise ValueError("record_topics must not be empty")
    return config


def expand_command(command):
    return [str(item).replace("{workspace}", WORKSPACE) for item in command]


def append_environment_path(environment, name, path):
    path = os.path.abspath(os.path.expanduser(path))
    existing = [item for item in environment.get(name, "").split(os.pathsep) if item]
    if path not in existing:
        existing.append(path)
    environment[name] = os.pathsep.join(existing)


def prepare_environment(config):
    environment = os.environ.copy()
    environment.setdefault("PYTHONUNBUFFERED", "1")
    px4 = config.get("px4_environment", {})
    source_root = os.path.abspath(os.path.expanduser(
        px4.get("source_root", "~/PX4_Firmware")))
    build_root = os.path.abspath(os.path.expanduser(
        px4.get("build_root", "~/PX4_Firmware/build/px4_sitl_default")))
    required = (
        source_root,
        os.path.join(source_root, "Tools", "sitl_gazebo"),
        build_root,
    )
    missing = [path for path in required if not os.path.isdir(path)]
    if missing:
        raise RuntimeError("PX4 environment paths missing: %s" % ", ".join(missing))
    append_environment_path(environment, "ROS_PACKAGE_PATH", source_root)
    append_environment_path(
        environment, "ROS_PACKAGE_PATH", os.path.join(source_root, "Tools", "sitl_gazebo"))
    append_environment_path(
        environment, "GAZEBO_PLUGIN_PATH", os.path.join(build_root, "build_gazebo"))
    append_environment_path(
        environment, "GAZEBO_MODEL_PATH",
        os.path.join(source_root, "Tools", "sitl_gazebo", "models"))
    append_environment_path(
        environment, "LD_LIBRARY_PATH", os.path.join(build_root, "build_gazebo"))
    return environment


def render_command(command):
    return " ".join(shlex.quote(str(item)) for item in command)


def command_exists(command):
    executable = command[0]
    if os.path.isabs(executable) or os.sep in executable:
        return os.path.isfile(executable) and os.access(executable, os.X_OK)
    return shutil.which(executable) is not None


def run_capture(command, timeout, environment, accepted=(0,)):
    try:
        result = subprocess.run(
            command, cwd=WORKSPACE, env=environment,
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, timeout=max(0.1, timeout))
    except subprocess.TimeoutExpired:
        return None, "timeout"
    if result.returncode not in accepted:
        return False, result.stdout.strip()
    return True, result.stdout.strip()


def read_sim_time(environment, timeout=1.5):
    """Return the current Gazebo /clock time in seconds, or None if unavailable."""
    ok, output = run_capture(
        ["rostopic", "echo", "-n", "1", "/clock"], timeout, environment)
    if ok is not True:
        return None
    seconds = re.search(r"\bsecs:\s*(-?\d+)", output)
    nanoseconds = re.search(r"\bnsecs:\s*(\d+)", output)
    if not seconds:
        return None
    return float(seconds.group(1)) + float(
        nanoseconds.group(1) if nanoseconds else 0) * 1e-9


def archive_fsm_label(result):
    """Create a stable filename component from the final recorded FSM state."""
    state = str(result.get("final_fsm_state") or "UNKNOWN").strip().upper()
    label = re.sub(r"[^A-Z0-9_-]+", "_", state).strip("_")
    if label.startswith("BLADE_"):
        try:
            blade_index = int(result.get("final_blade_index"))
        except (TypeError, ValueError):
            blade_index = None
        if blade_index and blade_index > 0:
            return "BLADE%d_%s" % (blade_index, label)
    return label or "UNKNOWN"


def wait_command(command, timeout, environment, contains=None, processes=None):
    deadline = time.monotonic() + timeout
    last_output = ""
    while time.monotonic() < deadline:
        if processes:
            failed = [item for item in processes if item.poll() is not None]
            if failed:
                detail = ", ".join("%s=%s" % (item.name, item.poll()) for item in failed)
                raise TrialError("FAIL_PROCESS_EXIT", "required process exited: " + detail)
        ok, output = run_capture(command, min(2.0, max(0.2, deadline - time.monotonic())),
                                 environment)
        last_output = output or last_output
        if ok is True and (contains is None or contains in output):
            return output
        time.sleep(0.25)
    raise TrialError(
        "FAIL_READINESS_TIMEOUT",
        "timeout waiting for %s; last=%s" % (render_command(command), last_output[-300:]))


def wait_for_master(timeout, environment, processes):
    return wait_command(["rosnode", "list"], timeout, environment,
                        processes=processes)


def wait_for_topic(topic, timeout, environment, processes, contains=None):
    return wait_command(["rostopic", "echo", "-n", "1", topic], timeout,
                        environment, contains=contains, processes=processes)


def write_json(path, value):
    with open(path, "w", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")


def write_summary(root, results):
    fields = (
        "angle_deg", "repeat", "attempt", "startup_attempts",
        "startup_retry_count", "classification", "bag_classification", "success", "bag",
        "candidate_count", "max_candidates_in_five", "stop_height_m",
        "max_height_m", "post_stop_median_abs_vz_mps",
        "five_second_overshoot_m", "geometry_converged", "matching_ack",
        "alignment_complete", "inspection_finished", "inspection_error",
        "inspection_fault", "final_fsm_state", "final_blade_index", "auto_land_seen",
        "landed", "disarmed_after_land", "startup_failure", "error",
    )
    path = os.path.join(root, "summary.csv")
    with open(path, "w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for result in results:
            writer.writerow(result)
    return path


class BatchRunner:
    def __init__(self, config, output_root, environment, dry_run=False):
        self.config = config
        self.output_root = output_root
        self.environment = environment
        self.dry_run = dry_run
        self.active_processes = []
        self.recorder = None
        self.current_label = None
        self.current_log_dir = None
        self.current_result_dir = None

    @property
    def timeouts(self):
        return self.config["timeouts"]

    def print_plan(self, angles, repeats):
        print("工作空间: %s" % WORKSPACE)
        print("输出目录: %s" % self.output_root)
        print("成功模式: %s" % self.config["success_mode"])
        print("启动阶段失败重试: %d 次" %
              int(self.config.get("startup_retries", 1)))
        print("实验矩阵: %s × %d" % (", ".join("%g°" % value for value in angles), repeats))
        print("仿真命令: %s" % render_command(
            expand_command(self.config["processes"]["simulation"])))
        for group in ("after_master", "algorithms", "blade_algorithms"):
            for spec in self.config["processes"].get(group, []):
                print("进程 %-28s %s" % (
                    spec["name"], render_command(expand_command(spec["command"]))))
        print("每轮录制话题: %d" % len(self.config["record_topics"]))

    def validate_commands(self):
        commands = [expand_command(self.config["processes"]["simulation"])]
        for group in ("after_master", "algorithms", "blade_algorithms"):
            commands.extend(expand_command(spec["command"])
                            for spec in self.config["processes"].get(group, []))
        commands.extend((["rosbag"], ["rosnode"], ["rostopic"],
                         [sys.executable, ANGLE_SETTER], [sys.executable, ANALYZER],
                         [TAKEOFF_SCRIPT]))
        missing = [command[0] for command in commands if not command_exists(command)]
        if missing:
            raise RuntimeError("missing executables: %s" % ", ".join(sorted(set(missing))))
        for path in (ANGLE_SETTER, ANALYZER):
            if not os.path.isfile(path):
                raise RuntimeError("missing helper: %s" % path)

    def _start(self, name, command, run_dir):
        expanded = expand_command(command)
        log_dir = self.current_log_dir or os.path.join(run_dir, "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, "%s.log" % name)
        print("  启动 %-26s %s" % (name, render_command(expanded)))
        process = ManagedProcess(name, expanded, log_path, self.environment)
        self.active_processes.append(process)
        return process

    def _check_processes(self):
        failed = [item for item in self.active_processes if item.poll() is not None]
        if failed:
            detail = ", ".join("%s=%s" % (item.name, item.poll()) for item in failed)
            raise TrialError("FAIL_PROCESS_EXIT", detail)

    def _stop_recorder(self):
        if self.recorder is None:
            return
        print("  正在安全结束 rosbag …")
        self.recorder.stop(float(self.timeouts["bag_stop_s"]), signal.SIGINT)
        self.recorder = None

    def _cleanup(self):
        self._stop_recorder()
        timeout = float(self.timeouts["process_stop_s"])
        for process in reversed(self.active_processes):
            process.stop(timeout, signal.SIGINT)
        self.active_processes = []

    def _set_angle(self, angle, run_dir):
        command = [
            sys.executable, ANGLE_SETTER,
            "--angle", str(angle),
            "--timeout", str(self.timeouts["angle_s"]),
        ]
        log_dir = self.current_log_dir or os.path.join(run_dir, "logs")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, "set_fan_angle.log")
        with open(log_path, "w", encoding="utf-8") as stream:
            result = subprocess.run(
                command, cwd=WORKSPACE, env=self.environment,
                stdin=subprocess.DEVNULL, stdout=stream,
                stderr=subprocess.STDOUT,
                timeout=float(self.timeouts["angle_s"]) + 3.0)
        if result.returncode != 0:
            raise TrialError("FAIL_ANGLE_SET", "angle setter exited %d" % result.returncode)

    def _start_recorder(self, run_dir):
        bag_dir = os.path.join(run_dir, "bags")
        log_dir = self.current_log_dir or os.path.join(run_dir, "logs")
        os.makedirs(bag_dir, exist_ok=True)
        os.makedirs(log_dir, exist_ok=True)
        bag_base = os.path.join(bag_dir, self.current_label or "experiment")
        command = [
            "rosbag", "record", "--lz4", "--buffsize=1024", "--min-space=2G",
            "-O", bag_base,
        ] + [str(topic) for topic in self.config["record_topics"]]
        self.recorder = ManagedProcess(
            "rosbag", command, os.path.join(run_dir, "logs", "rosbag.log"),
            self.environment)
        time.sleep(1.0)
        if self.recorder.poll() is not None:
            raise TrialError("FAIL_ROSBAG_START", "rosbag record exited early")
        return bag_base + ".bag"

    def _trigger_takeoff(self):
        command = [TAKEOFF_SCRIPT, "--run"]
        environment = self.environment.copy()
        environment["WINDBLADE_TAKEOFF_HEIGHT"] = str(
            float(self.config["takeoff_height_m"]))
        ok, output = run_capture(command, 8.0, environment)
        if ok is not True:
            raise TrialError("FAIL_TAKEOFF_REQUEST", output)

    def _wait_for_takeoff(self):
        topic = "/xtdrone/iris_0/auto_takeoff_offboard/status"
        deadline = time.monotonic() + float(self.timeouts["takeoff_s"])
        last = ""
        while time.monotonic() < deadline:
            self._check_processes()
            ok, output = run_capture(
                ["rostopic", "echo", "-n", "1", topic], 2.0, self.environment)
            if output:
                last = output
            if ok is True and "ACTIVE" in output:
                return
            if ok is True and "FAILED" in output:
                raise TrialError("FAIL_TAKEOFF", output)
            time.sleep(0.25)
        raise TrialError("FAIL_TAKEOFF", "takeoff timeout; last=%s" % last[-300:])

    def _wait_for_outcome(self, angle):
        timeout_key = {
            "full_pipeline": "full_pipeline_sim_s",
            "inspection_only": "inspection_sim_s",
        }.get(self.config["success_mode"], "stop_s")
        sim_timeout = float(self.timeouts[timeout_key])
        wall_timeout_key = {
            "full_pipeline": "full_pipeline_wall_s",
            "inspection_only": "inspection_wall_s",
        }.get(self.config["success_mode"])
        wall_timeout = (float(self.timeouts[wall_timeout_key])
                        if wall_timeout_key else sim_timeout)
        wall_deadline = time.monotonic() + wall_timeout
        start_sim_time = read_sim_time(self.environment)
        if start_sim_time is None:
            raise TrialError("FAIL_SIM_CLOCK_UNAVAILABLE",
                             "cannot read /clock before inspection wait")
        stop_seen = False
        started = time.monotonic()
        last_display = 0.0
        display_is_tty = bool(sys.stdout.isatty())
        while time.monotonic() < wall_deadline:
            self._check_processes()
            ok, output = run_capture(
                ["rostopic", "echo", "-n", "1", "/wtb/climb/stop"],
                1.5, self.environment)
            if ok is True and "data: True" in output:
                stop_seen = True
            now = time.monotonic()
            if now - last_display >= 2.0:
                current_sim_time = read_sim_time(self.environment)
                sim_elapsed = (max(0.0, current_sim_time - start_sim_time)
                               if current_sim_time is not None else None)
                if sim_elapsed is not None and sim_elapsed >= sim_timeout:
                    raise TrialError(
                        "FAIL_INSPECTION_SIM_TIMEOUT",
                        "inspection exceeded %.0fs simulated time" % sim_timeout)
                fsm_ok, fsm_output = run_capture(
                    ["rostopic", "echo", "-n", "1", "/wtb/climb/fsm_state"],
                    1.5, self.environment)
                stage = "UNKNOWN"
                if fsm_ok is True:
                    for line in fsm_output.splitlines():
                        if "data:" in line:
                            stage = line.split("data:", 1)[1].strip().strip('"')
                            break
                sim_text = ("%s/%s" % (
                    time.strftime("%M:%S", time.gmtime(sim_elapsed)),
                    time.strftime("%M:%S", time.gmtime(sim_timeout)))
                    if sim_elapsed is not None else "不可用")
                progress = "[批量] 角度=%g° 状态=%s 仿真=%s 实际=%s" % (
                    float(angle), stage, sim_text,
                    time.strftime("%M:%S", time.gmtime(max(0.0, now - started))))
                if display_is_tty:
                    sys.stdout.write("\r\033[2K" + progress)
                    sys.stdout.flush()
                else:
                    print(progress)
                last_display = now
            if stop_seen and self.config["success_mode"] == "stop_and_hold":
                return
            if stop_seen and self.config["success_mode"] in (
                    "inspection_only", "full_pipeline"):
                ok, output = run_capture(
                    ["rostopic", "echo", "-n", "1",
                     "/wtb/climb/fsm_state"],
                    1.5, self.environment)
                if ok is True and "INSPECTION_ERROR" in output:
                    _, fault = run_capture([
                        "rostopic", "echo", "-n", "1",
                        "/wtb/blade_inspection/fault"], 1.5, self.environment)
                    raise TrialError(
                        "FAIL_INSPECTION_ERROR",
                        (fault.strip() if fault and fault != "timeout" else
                         "inspection FSM entered INSPECTION_ERROR; see node logs"))
                if ok is True and "INSPECTION_FINISHED" in output:
                    if display_is_tty:
                        sys.stdout.write("\n")
                        sys.stdout.flush()
                    return
            time.sleep(0.25)
        raise TrialError(
            "FAIL_INSPECTION_WALL_TIMEOUT",
            "inspection exceeded %.0fs real elapsed time before %.0fs simulated time" %
            (wall_timeout, sim_timeout))

    def _land_and_wait(self):
        print("  三片叶片巡检完成，请求AUTO.LAND …")
        ok, output = run_capture([
            "rosservice", "call", "/iris_0/mavros/set_mode",
            "base_mode: 0\ncustom_mode: 'AUTO.LAND'",
        ], 8.0, self.environment)
        if ok is not True or "mode_sent: True" not in output:
            raise TrialError("FAIL_LAND_REQUEST", output)

        deadline = time.monotonic() + float(self.timeouts["landing_s"])
        while time.monotonic() < deadline:
            self._check_processes()
            landed_ok, landed = run_capture([
                "rostopic", "echo", "-n", "1",
                "/iris_0/mavros/extended_state"], 2.0, self.environment)
            state_ok, state = run_capture([
                "rostopic", "echo", "-n", "1",
                "/iris_0/mavros/state"], 2.0, self.environment)
            if (landed_ok is True and "landed_state: 1" in landed and
                    state_ok is True and "armed: False" in state):
                print("  飞行器已落地并解除武装")
                return
            time.sleep(0.5)
        raise TrialError("FAIL_LANDING_TIMEOUT", "AUTO.LAND did not reach disarmed landed state")

    def _analyze(self, bag_path, angle, run_dir):
        result_dir = self.current_result_dir or os.path.join(run_dir, "results")
        os.makedirs(result_dir, exist_ok=True)
        result_path = os.path.join(result_dir, "result.json")
        command = [
            sys.executable, ANALYZER, bag_path,
            "--angle", str(angle),
            "--success-mode", self.config["success_mode"],
            "--output", result_path,
        ]
        completed = subprocess.run(
            command, cwd=WORKSPACE, env=self.environment,
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        if not os.path.isfile(result_path):
            raise TrialError("FAIL_BAG_ANALYSIS", completed.stdout[-1000:])
        with open(result_path, "r", encoding="utf-8") as stream:
            return json.load(stream)

    def _run_trial_once(self, angle, repeat, attempt=1):
        base_label = "angle_%03d_run_%02d" % (round(float(angle)), repeat)
        label = base_label if attempt == 1 else "%s_retry_%02d" % (
            base_label, attempt - 1)
        run_dir = self.output_root
        self.current_label = label
        self.current_log_dir = os.path.join(self.output_root, "logs", label)
        self.current_result_dir = os.path.join(self.output_root, "results", label)
        os.makedirs(self.current_log_dir, exist_ok=False)
        os.makedirs(self.current_result_dir, exist_ok=False)
        os.makedirs(os.path.join(self.output_root, "bags"), exist_ok=True)
        print("\n[%s] 开始" % label)
        bag_path = os.path.join(self.output_root, "bags", "%s.bag" % label)
        orchestration_error = None
        startup_phase = True
        startup_stage = "simulation"
        try:
            simulation = self._start(
                "simulation", self.config["processes"]["simulation"], run_dir)
            startup_stage = "ros_master"
            wait_for_master(float(self.timeouts["ros_master_s"]), self.environment,
                            [simulation])

            # A running ROS master is much earlier than a usable PX4/Gazebo
            # simulation.  The legacy communication process intentionally
            # exits when started before FCU connection, and the truth bridge
            # cannot resolve iris_0 before Gazebo finishes spawning it.
            simulation_ready_timeout = float(self.timeouts["ros_master_s"])
            startup_stage = "gazebo_clock"
            print("  等待Gazebo时钟")
            wait_for_topic("/clock", simulation_ready_timeout,
                           self.environment, [simulation])
            startup_stage = "gazebo_model"
            print("  等待iris_0模型生成")
            wait_for_topic("/gazebo/model_states", simulation_ready_timeout,
                           self.environment, [simulation], contains="iris_0")
            startup_stage = "mavros_fcu"
            print("  等待MAVROS连接FCU")
            wait_for_topic("/iris_0/mavros/state", simulation_ready_timeout,
                           self.environment, [simulation], contains="connected: True")

            startup_stage = "set_fan_angle"
            print("  设置并锁定风机角度 %.1f°" % angle)
            self._set_angle(angle, run_dir)

            for spec in self.config["processes"].get("after_master", []):
                startup_stage = "after_master:%s" % spec["name"]
                self._start(spec["name"], spec["command"], run_dir)

            ready_timeout = float(self.timeouts["topic_ready_s"])
            for topic in self.config.get("readiness_topics", []):
                startup_stage = "topic:%s" % topic
                print("  等待话题 %s" % topic)
                wait_for_topic(topic, ready_timeout, self.environment,
                               self.active_processes)

            for spec in self.config["processes"].get("algorithms", []):
                startup_stage = "algorithm:%s" % spec["name"]
                self._start(spec["name"], spec["command"], run_dir)
            for spec in self.config["processes"].get("blade_algorithms", []):
                startup_stage = "blade_algorithm:%s" % spec["name"]
                self._start(spec["name"], spec["command"], run_dir)
            startup_stage = "topic:/wtb/climb/fsm_state"
            wait_for_topic("/wtb/climb/fsm_state", ready_timeout,
                           self.environment, self.active_processes)
            startup_stage = "topic:/xtdrone/iris_0/auto_takeoff_offboard/status"
            wait_for_topic("/xtdrone/iris_0/auto_takeoff_offboard/status",
                           ready_timeout, self.environment, self.active_processes)
            startup_stage = "topic:/blade_px4_controller/status"
            print("  确认叶片控制器已注册")
            wait_for_topic("/blade_px4_controller/status", ready_timeout,
                           self.environment, self.active_processes)
            startup_stage = "topic:/wtb/blade_inspection/px4_ready"
            wait_for_topic("/wtb/blade_inspection/px4_ready", ready_timeout,
                           self.environment, self.active_processes)

            startup_stage = "rosbag_start"
            bag_path = self._start_recorder(run_dir)
            print("  请求自动起飞 %.1f m" % float(self.config["takeoff_height_m"]))
            startup_stage = "takeoff_request"
            self._trigger_takeoff()
            startup_stage = "takeoff_wait"
            self._wait_for_takeoff()
            startup_phase = False
            startup_stage = "inspection_wait"
            print("  OFFBOARD已接管，等待实验结果 …")
            self._wait_for_outcome(angle)
            if self.config["success_mode"] == "full_pipeline":
                self._land_and_wait()
            time.sleep(float(self.config["post_roll_s"]))
        except (TrialError, subprocess.TimeoutExpired, OSError) as error:
            if isinstance(error, TrialError):
                orchestration_error = {
                    "classification": error.classification,
                    "message": str(error),
                }
            else:
                orchestration_error = {
                    "classification": (
                        "FAIL_STARTUP_TIMEOUT" if
                        isinstance(error, subprocess.TimeoutExpired) and startup_phase
                        else "FAIL_ORCHESTRATION"),
                    "message": "%s: %s" % (type(error).__name__, error),
                }
            orchestration_error["phase"] = "startup" if startup_phase else "mission"
            orchestration_error["stage"] = startup_stage
            orchestration_error["startup_failure"] = bool(
                startup_phase and
                orchestration_error["classification"] in STARTUP_RETRY_CLASSIFICATIONS)
            print("  本轮异常: %s" % orchestration_error["message"])
            if orchestration_error["startup_failure"]:
                write_json(os.path.join(self.current_result_dir, "startup_failure.json"), {
                    "angle_deg": float(angle),
                    "repeat": int(repeat),
                    "attempt": int(attempt),
                    "classification": orchestration_error["classification"],
                    "stage": startup_stage,
                    "message": orchestration_error["message"],
                })
        finally:
            self._cleanup()

        if os.path.isfile(bag_path):
            try:
                result = self._analyze(bag_path, angle, run_dir)
            except TrialError as error:
                result = {
                    "classification": error.classification,
                    "success": False,
                    "error": str(error),
                    "bag": bag_path,
                }
        else:
            result = {
                "classification": (orchestration_error or {}).get(
                    "classification", "FAIL_NO_BAG"),
                "success": False,
                "error": (orchestration_error or {}).get("message", "bag file missing"),
                "bag": bag_path,
            }
        if orchestration_error:
            result["orchestration"] = orchestration_error
            # The runner observes terminal causes that cannot always be inferred
            # from a bag cut at cleanup time (for example simulated-time timeout).
            # Preserve the offline diagnosis, but use the observed terminal cause
            # for the summary and bag file name.
            result["bag_classification"] = result.get("classification")
            result["classification"] = orchestration_error["classification"]
            result["success"] = False
            result["error"] = orchestration_error["message"]
        result["angle_deg"] = float(angle)
        result["repeat"] = int(repeat)
        result["attempt"] = int(attempt)
        result["startup_failure"] = bool(
            (orchestration_error or {}).get("startup_failure", False))
        tower_result = {key: result[key] for key in (
            "angle_deg", "actual_angle_deg", "angle_error_deg",
            "tower_profile_ready", "stop_time_s", "confirmed_time_s",
        ) if key in result}
        tower_result["success"] = bool(
            result.get("stop_time_s") is not None and
            result.get("confirmed_time_s") is not None)
        tower_result["classification"] = (
            "PASS_TOWER_STOP" if tower_result["success"] else "FAIL_TOWER_STOP")
        write_json(os.path.join(self.current_result_dir, "tower_result.json"), tower_result)
        write_json(os.path.join(self.current_result_dir, "result.json"), result)
        print("[%s] %s" % (label, result["classification"]))
        return result

    def run_trial(self, angle, repeat):
        """Run one angle, retrying only startup readiness failures."""
        retry_limit = int(self.config.get("startup_retries", 1))
        attempts = []
        for attempt in range(1, retry_limit + 2):
            result = self._run_trial_once(angle, repeat, attempt)
            attempts.append(result)
            if not result.get("startup_failure") or attempt > retry_limit:
                break
            print(
                "  启动阶段失败，原因已记录；清理后对 %.1f° 重试（第 %d/%d 次） …" %
                (float(angle), attempt, retry_limit))
            time.sleep(float(self.config.get("startup_retry_delay_s", 5.0)))

        final = attempts[-1]
        final["startup_attempts"] = len(attempts)
        final["startup_retry_count"] = max(0, len(attempts) - 1)
        if len(attempts) > 1:
            retry_label = "angle_%03d_run_%02d" % (round(float(angle)), repeat)
            retry_dir = os.path.join(self.output_root, "results", retry_label)
            os.makedirs(retry_dir, exist_ok=True)
            write_json(os.path.join(retry_dir, "startup_retries.json"), {
                "angle_deg": float(angle),
                "repeat": int(repeat),
                "attempts": [
                    {
                        "attempt": int(item.get("attempt", index + 1)),
                        "classification": item.get("classification"),
                        "success": bool(item.get("success")),
                        "startup_failure": bool(item.get("startup_failure")),
                        "error": item.get("error"),
                        "bag": item.get("bag"),
                    }
                    for index, item in enumerate(attempts)
                ],
            })
        return final

    def run(self, angles, repeats):
        os.makedirs(self.output_root, exist_ok=False)
        os.makedirs(os.path.join(self.output_root, "bags"), exist_ok=True)
        os.makedirs(os.path.join(self.output_root, "logs"), exist_ok=True)
        os.makedirs(os.path.join(self.output_root, "results"), exist_ok=True)
        self.print_plan(angles, repeats)
        if self.dry_run:
            print("dry-run完成：未启动ROS、Gazebo或录包进程。")
            return []
        results = []
        try:
            for angle in angles:
                for repeat in range(1, repeats + 1):
                    result = self.run_trial(angle, repeat)
                    results.append(result)
                    write_summary(self.output_root, results)
                    if not (angle == angles[-1] and repeat == repeats):
                        print("等待 %.1f 秒，让Gazebo/PX4端口释放 …" %
                              float(self.config["between_runs_s"]))
                        time.sleep(float(self.config["between_runs_s"]))
        except KeyboardInterrupt:
            print("\n收到中断，正在安全结束当前bag和本轮进程 …")
            self._cleanup()
        summary = write_summary(self.output_root, results)
        print("\n批量实验结束，汇总：%s" % summary)
        return results


def parse_angles(value):
    result = []
    for item in value.split(","):
        item = item.strip()
        if item:
            result.append(float(item))
    if not result:
        raise argparse.ArgumentTypeError("angle list is empty")
    return result


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=DEFAULT_CONFIG)
    parser.add_argument("--angles", type=parse_angles, default=None,
                        help="Comma-separated override, for example 45,60,75.")
    parser.add_argument("--repeats", type=int, default=None)
    parser.add_argument("--output-root", default=None)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--check-config", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    config = load_config(os.path.abspath(args.config))
    angles = args.angles if args.angles is not None else [float(x) for x in config["angles"]]
    repeats = int(args.repeats if args.repeats is not None else config["repeats"])
    if repeats < 1:
        raise ValueError("repeats must be positive")
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    output_root = os.path.abspath(args.output_root or os.path.join(
        WORKSPACE, "experiment_results",
        "%s_%s" % (config["experiment_name"], timestamp)))
    environment = prepare_environment(config)
    runner = BatchRunner(config, output_root, environment, dry_run=args.dry_run)
    def stop_on_parent_signal(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_on_parent_signal)
    signal.signal(signal.SIGHUP, stop_on_parent_signal)
    runner.validate_commands()
    if args.check_config:
        runner.print_plan(angles, repeats)
        print("配置与命令检查通过。")
        return 0
    runner.run(angles, repeats)
    return 0


if __name__ == "__main__":
    sys.exit(main())
