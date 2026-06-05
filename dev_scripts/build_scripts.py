#!/usr/bin/env python3

"""
Requirements:
    python3
    git
    docker
    bear
"""

import argparse
import logging
import multiprocessing
import os
import platform
import subprocess
import sys
import tempfile
import typing
from pathlib import Path

logger = logging.getLogger("build_scripts")
repository_root = Path.cwd()


class ColorFormatter(logging.Formatter):
    # ASCII Control sequences
    grey = "\x1b[38;20m"
    yellow = "\x1b[33;20m"
    red = "\x1b[31;20m"
    bold_red = "\x1b[31;1m"
    reset = "\x1b[0m"
    format = "%(asctime)s - %(name)s - [%(levelname)s] - %(message)s (%(filename)s:%(lineno)d)"

    FORMATS = {
        logging.DEBUG: grey + format + reset,
        logging.INFO: grey + format + reset,
        logging.WARNING: yellow + format + reset,
        logging.ERROR: red + format + reset,
        logging.CRITICAL: bold_red + format + reset,
    }

    def format(self, record):
        log_fmt = self.FORMATS.get(record.levelno)
        formatter = logging.Formatter(log_fmt)
        return formatter.format(record)


def setup_logging() -> None:
    logger.setLevel(logging.DEBUG)  # Global level

    ch = logging.StreamHandler()
    ch.setLevel(logging.INFO)
    ch.setFormatter(ColorFormatter())
    logger.addHandler(ch)


def ensure_cwd() -> None:
    """
    For simplicity sake, this script is only meant to be run from the root of
    this repository, so the cwd must be able to see the directories dev_scripts
    and firmware as its children.

    Raises:
        RuntimeError: If this script is run from the wrong directory.
    """

    children = [x.stem for x in repository_root.iterdir() if x.is_dir()]

    if "firmware" not in children:
        msg = f'This script must be run from the root of the repository, currently at "{repository_root}". Bailing'
        logger.fatal(msg)
        raise RuntimeError(msg)


# Arguments for the STM32CubeIDE cli.
# Theoretically any regex is valid, but no reason to be so generic.
VALID_BUILD_PROFILE = typing.Literal[".*/Debug", ".*/Release", ".*/.*"]
VALID_BUILD_PROFILE_LIST = typing.get_args(VALID_BUILD_PROFILE)
VALID_BUILD_TYPE = typing.Literal["build", "cleanBuild"]
VALID_BUILD_TYPE_LIST = typing.get_args(VALID_BUILD_TYPE)


def valid_build_profile(build_profile: str) -> bool:
    return build_profile in VALID_BUILD_PROFILE_LIST


def valid_build_type(build_type: str) -> bool:
    return build_type in VALID_BUILD_TYPE_LIST


def find_stm() -> Path:
    """
    This function tries to find the STM32CubeIDE installation folder, but since
    it isn't standardized, the only reasonable thing to do is to try to look in
    the default installation paths, doing much more than that would require
    searching the whole computer. Since this is so fragile, it might be of your
    interest to manually set the env variable TBD, or edit the cache created by
    this script.

    Raises:
        RuntimeError: If run in a unsupported OS, or if couldn't find the
            folder.

    Returns:
        Path: Path to the IDE directory (parent to the executable and plugins
            folder).
    """

    # TODO try accessing our cache first

    def find_in_linux() -> Path | None:
        # Trying flatpak first
        process_result = subprocess.run(
            ["flatpak", "info", "com.st.STM32CubeIDE", "-l"], capture_output=True
        )
        if process_result.returncode == 0:
            flatpak_ide_folder = process_result.stdout.decode().strip()
            return Path(flatpak_ide_folder) / "files" / "stm32cubeide"
        else:
            logger.debug(
                f'Flatpak could not return STM32CubeIDE info:\nstdout: {process_result.stdout}\nstderr: "{process_result.stderr}".'
            )

        # The flatpak version is not installed or was not found, trying a
        # "normal" installation. This does not have a default path if using the
        # generic installer, as it is configured in the install script by the
        # user.
        logger.debug(
            "Trying ST/STM32CubeIDE_1.../STM32CubeIDE and /opt/st/stm32cubeide_1..."
        )

        ide_path = list()
        # Trying the same path as in windows
        ide_path += list(Path.home().glob("ST/STM32CubeIDE_1*/STM32CubeIDE"))
        # Trying the default installation path of the deb installer:
        ide_path += list(Path("/").glob("opt/st/stm32cubeide_1.*"))

        if len(ide_path) > 0:
            chosen_ide = ide_path[0]
            return chosen_ide
        else:
            return None

    def find_in_windows() -> Path:
        # Windows default path: "C:\ST\STM32CubeIDE_1.12.0"
        st_root = Path("C:/ST")
        # Looking for any IDE, should it be limited to only one version?
        ide_folder = list(st_root.glob("STM32CubeIDE_*/STM32CubeIDE"))
        return ide_folder[0]

    system = platform.system()
    stm32cubeide_path = None

    if system == "Linux":
        stm32cubeide_path = find_in_linux()
    elif system == "Windows":
        stm32cubeide_path = find_in_windows()
    else:
        err_msg = f'Unsupported system: "{system}"'
        logger.error(err_msg)
        raise RuntimeError(err_msg)

    if stm32cubeide_path is None:
        err_msg = "Could not find STM32 installation path, use environment variable: TODO instead, or try to update cache manually."
        logger.error(err_msg)
        raise RuntimeError(err_msg)
    else:
        logger.info(f"Found IDE base folder in: {stm32cubeide_path}")

    # Check if the plugin folder is a children of this, so we are sure that it
    # is the expected file.
    children = [x.stem for x in stm32cubeide_path.iterdir() if x.is_dir()]

    if "plugins" not in children:
        err_msg = f'The IDE path found: "{stm32cubeide_path}" does not contain the plugins folder as a child, there is something wrong, and we can\'t proceed.'
        logger.error(err_msg)
        raise RuntimeError(err_msg)

    # TODO update cache
    return stm32cubeide_path


def get_gnu_tools() -> Path:
    # TODO try cache

    ide_base_directory = find_stm()

    gnu_tools_directory = list(
        ide_base_directory.glob("plugins/*gnu-tools-for-stm32*/tools")
    )

    if not gnu_tools_directory:
        err_msg = f'Could not find gnu-tools-for-stm32 inside the ide directory: "{ide_base_directory}"'
        logger.error(err_msg)
        raise RuntimeError(err_msg)

    # TODO update cache

    return gnu_tools_directory[0]


def get_make() -> Path:
    # TODO try cache

    ide_base_directory = find_stm()

    gnu_tools_directory = list(
        ide_base_directory.glob("plugins/*externaltools.make*/tools")
    )

    if not gnu_tools_directory:
        err_msg = f'Could not find externaltools.make inside the ide directory: "{ide_base_directory}"'
        logger.error(err_msg)
        raise RuntimeError(err_msg)

    # TODO update cache

    return gnu_tools_directory[0]


def set_stm_toolchain(env: dict[str, str]) -> dict[str, str]:
    """
    Add the path to the gnu toolchain and make program used by the IDE to a
    copy of the passed environment.

    Args:
        env (dict[str, str]): A environment that will be used as a base.

    Returns:
        dict[str, str]: A copy of the passed environment, but with the
            incremented path.
    """
    tool_chain_path = get_gnu_tools() / "bin"
    make_path = get_make() / "bin"

    env_copy: dict[str, str] = env.copy()

    env_copy["PATH"] = (
        str(tool_chain_path)
        + os.pathsep
        + str(make_path)
        + os.pathsep
        + env_copy["PATH"]
    )
    return env_copy


def fast_build(build_profile: str = "Debug") -> bool:
    """Tries to run a build using the make file generated by the IDE.

    Args:
        build_profile (str, optional): The profile generated by the IDE,
            usually Debug or Release. Defaults to "Debug".

    Returns:
        bool: True if the make command returned 0.
    """
    env = set_stm_toolchain(os.environ)  # ty:ignore[invalid-argument-type]

    process_result = subprocess.run(
        [
            "make",
            "all",
            f"-j{multiprocessing.cpu_count()}",
            f"--directory=firmware/{build_profile}",
        ],
        capture_output=True,
        env=env,
    )
    logger.info(
        f"make was called\nstdout:\n{process_result.stdout.decode()}\n\nstderr:\n{process_result.stderr.decode()}\n\n"
    )

    if process_result.returncode != 0:
        logger.error(f"Make build failed with return code: {process_result.returncode}")

    return process_result.returncode == 0


def ide_build(
    build_type: VALID_BUILD_TYPE = "build",
    build_profile: VALID_BUILD_PROFILE = ".*/Debug",
) -> bool:
    """
    This function launches STM32CubeIDE installed for a headless build
    of STM32CubeIDE projects in the current directory.

    This script imports all STM32CubeIDE projects found in the repository
    (recursively) and builds them using the specified configuration.

    A temporary Eclipse workspace is created, so the user workspace is not
    affected, but the workspace is ephemeral so it will be deleted on reboot.
    Multiple builds with the same project name may conflict the same as normal
    workspace.

    Args:
        build_type (VALID_BUILD_TYPE, optional): "build" or "cleanBuild".
            Configures if it will be common incremental build or a full one
            respectively. Defaults to "build"
        build_profile (VALID_BUILD_PROFILE, optional): ".*/Debug" or
            ".*/Release" or ".*/.*" (all). It refers to which configuration
            will be built. Defaults to ".*/Debug".

    Returns:
        bool: True if the IDE command returned the code 0.
    """

    if not valid_build_type(build_type):
        err_msg = f'Invalid build type: "{build_type}"'
        logger.fatal(err_msg)
        raise ValueError(err_msg)

    if not valid_build_profile(build_profile):
        err_msg = f'Invalid build type: "{build_profile}"'
        logger.fatal(err_msg)
        raise ValueError(err_msg)

    CubeIDE_command = find_stm() / "stm32cubeide"

    # Temporary Eclipse workspace directory.
    # TODO save this in cache for reuse
    workspace_path = Path(tempfile.mkdtemp(prefix="temporary_workspace"))

    process_result = subprocess.run(
        [CubeIDE_command]
        + ["-importAll", repository_root]
        + ["--launcher.suppressErrors"]
        + ["-nosplash"]
        + ["-application", "org.eclipse.cdt.managedbuilder.core.headlessbuild"]
        + ["-data", workspace_path]
        + [f"-{build_type}", build_profile]
    )
    logger.info(
        f'STM32CubeIDE build run:\nstdout: {process_result.stdout}\nstderr: "{process_result.stderr}".'
    )
    if process_result.returncode != 0:
        logger.error(f"ide build failed with return code: {process_result.returncode}")

    return process_result.returncode == 0


def fast_build_with_fallback(build_profile: str = "Debug") -> bool:
    result = fast_build(build_profile)
    if result:
        return result

    logger.info("Fast build failed, trying fallback.")

    # Make failed, there can be a multitude of reasons, none of which we
    # can really discern, except perhaps for non existence, in any case,
    # let's try to fallback to a full build from the IDE

    build_profile = ".*/" + build_profile

    result = ide_build("cleanBuild", build_profile)  # ty:ignore[invalid-argument-type]
    if result:
        return result

    logger.error("Fallback failed.")
    return result


def make_compile_commands(build_profile: VALID_BUILD_PROFILE = ".*/Debug") -> bool:
    """
    It uses bear to trace a full build process and generate a compile commands
    database, modifies the output to include additional system headers, and
    removes incompatible flags. This is very useful for clangd so you can have
    a nice experience out of the IDE.

    Args:
        build_profile (VALID_BUILD_PROFILE, optional): _description_. Defaults to ".*/Debug".

    Returns:
        bool: _description_
    """

    # Build with bear
    this_script = Path(__file__).resolve()
    # Run the build script with bear to generate compile_commands.json
    # This is a really scuffed way of doing this, this script is calling itself
    # but with bear watching the calls.
    process_result = subprocess.run(
        ["bear", "--", sys.executable, this_script, "ide_build"]
        + [f"--build_profile={build_profile}"]
        + ["--build_type=cleanBuild"]
    )
    if process_result.returncode != 0:
        logger.error("During make_compile_commands, clean build failed")
        return False

    # Patching compile_commands.json

    # Find the STM32 GNU toolchain path (used for system includes)
    tool_chain_path = get_gnu_tools()

    # Construct the include path flag to inject into the JSON
    include_path = f'"-I{tool_chain_path}/arm-none-eabi/include",'

    compile_commands_path = Path("compile_commands.json")
    compile_commands = compile_commands_path.read_text()

    # Inject the system include path just after an existing local include, this
    # is required so the tooling finds the libraries for embedded use instead
    # of the system ones.

    # This local include path may need to be adjusted depending on the project
    # layout
    old_flag = (
        '"-I../Core/Inc",'  # This is an arbitrary anchor, it could be any other flag.
    )
    new_flag = f"{old_flag}\n{include_path}"
    compile_commands = compile_commands.replace(old_flag, new_flag)

    # Remove STM GCC version specific flags not recognized by clang or other tools.
    compile_commands = compile_commands.replace('"-fcyclomatic-complexity",', "")

    compile_commands_path.write_text(compile_commands)

    return True


def apply_build_patch() -> bool:
    patches_to_apply = [
        ("microros", "micro_ros_stm32cubemx_utils"),
        ("rtt", "lma_third_party/RTT"),
    ]

    all_ok = True

    for patch_name, patch_directory in patches_to_apply:
        process_result = subprocess.run(
            ["git", "apply", f"{repository_root / f'patches/{patch_name}.patch'}"],
            cwd=repository_root / f"firmware/{patch_directory}",
            capture_output=True,
        )
        if process_result.stdout:
            logger.info(f"stdout:\n{process_result.stdout.decode()}")
        if process_result.stderr:
            logger.info(f"stderr:\n{process_result.stderr.decode()}")

        if process_result.returncode == 0:
            logger.info(f'Patch "{patch_name}" applied.')
        else:
            logger.error(
                f'Git patch "{patch_name}" failed with return code: {process_result.returncode}'
            )
            all_ok = False

    return all_ok


def build_libmicroros() -> bool:
    # This is just a convenience for running the instructions in:
    # https://github.com/micro-ROS/micro_ros_stm32cubemx_utils .

    docker_version = "jazzy"

    process_result = subprocess.run(
        [
            "docker",
            "pull",
            f"microros/micro_ros_static_library_builder:{docker_version}",
        ]
    )
    if process_result.returncode != 0:
        logger.error(
            f"docker pull failed with return code: {process_result.returncode}"
        )
        return False

    subprocess.run(
        ["docker", "run", "--rm"]
        + [f"-v{repository_root / 'firmware'}:/project"]
        + [
            "--env",
            "MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide",
        ]
        + ["--env", f"HOST_PROJECT_FOLDER={repository_root / 'firmware'}"]
        # This is a custom env variable that is only used if the our debug
        # configuration patch has been applied (otherwise it makes no
        # difference), which is different from the build patch.
        + [f"microros/micro_ros_static_library_builder:{docker_version}"]
    )

    if process_result.returncode != 0:
        logger.error(f"docker run failed with return code: {process_result.returncode}")
    return process_result.returncode == 0


def parse_args():
    def compile_commands_func(args):
        return make_compile_commands(args.build_profile)

    def ide_build_func(args):
        kwargs = {}
        if args.build_type:
            kwargs["build_type"] = args.build_type
        if args.build_profile:
            kwargs["build_profile"] = args.build_profile
        return ide_build(**kwargs)

    def fast_build_func(args):
        kwargs = {}
        if args.build_profile:
            kwargs["build_profile"] = args.build_profile
        return fast_build(**kwargs)

    def fast_build_with_fallback_func(args):
        kwargs = {}
        if args.build_profile:
            kwargs["build_profile"] = args.build_profile
        return fast_build_with_fallback(**kwargs)

    def apply_build_patch_func(args):
        return apply_build_patch()

    def build_libmicroros_func(args):
        return build_libmicroros()

    parser = argparse.ArgumentParser()
    # parser.add_argument("--log_level", action=)
    subparser = parser.add_subparsers(dest="command", required=True)

    # Generate compile commands

    compile_commands_parser = subparser.add_parser("compile_commands")
    compile_commands_parser.add_argument(
        "--build_profile", type=str, choices=VALID_BUILD_PROFILE_LIST, required=True
    )
    compile_commands_parser.set_defaults(func=compile_commands_func)

    # Build via IDE

    compile_commands_parser = subparser.add_parser("ide_build")
    compile_commands_parser.add_argument(
        "--build_type", type=str, choices=VALID_BUILD_TYPE_LIST
    )
    compile_commands_parser.add_argument(
        "--build_profile", type=str, choices=VALID_BUILD_PROFILE_LIST
    )
    compile_commands_parser.set_defaults(func=ide_build_func)

    # Build via make

    compile_commands_parser = subparser.add_parser("fast_build")
    compile_commands_parser.add_argument(
        "--build_profile", type=str, choices=["Debug", "Release"]
    )
    compile_commands_parser.set_defaults(func=fast_build_func)

    # Build via make with ide fallback

    compile_commands_parser = subparser.add_parser("fast_build_with_fallback")
    compile_commands_parser.add_argument(
        "--build_profile", type=str, choices=["Debug", "Release"]
    )
    compile_commands_parser.set_defaults(func=fast_build_with_fallback_func)

    # Apply the patches required for build

    compile_commands_parser = subparser.add_parser("apply_build_patch")
    compile_commands_parser.set_defaults(func=apply_build_patch_func)

    # Build libmicroros with docker

    compile_commands_parser = subparser.add_parser("build_libmicroros")
    compile_commands_parser.set_defaults(func=build_libmicroros_func)

    return parser.parse_args()


def main() -> None:
    setup_logging()
    ensure_cwd()
    args = parse_args()
    if not args.func(args):
        logger.fatal("Return code indicates failure.")
        exit(1)
    logger.info("Finished")


if __name__ == "__main__":
    main()
