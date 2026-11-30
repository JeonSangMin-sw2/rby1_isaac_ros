"""The cuMotion image layer: what it must never do, and what it must refuse to ship."""

import hashlib
from pathlib import Path
import re

import pytest

DOCKER = Path(__file__).resolve().parent.parent.parent / 'docker'
DOCKERFILE = (DOCKER / 'Dockerfile.cumotion').read_text()


def instructions(text):
    """Dockerfile instructions with continuations joined and comments dropped."""
    steps, current = [], ''
    for line in text.splitlines():
        if line.lstrip().startswith('#') or not line.strip():
            continue
        current += ' ' + line.rstrip().rstrip('\\')
        if not line.rstrip().endswith('\\'):
            steps.append(current.strip())
            current = ''
    return steps


STEPS = instructions(DOCKERFILE)
CODE = '\n'.join(STEPS)  # what Docker executes; the comments may name what to avoid


def step_index(fragment):
    return next(i for i, line in enumerate(STEPS) if fragment in line)


def test_never_installs_over_the_ros_distro_setup_scripts():
    """colcon --install-base /opt/ros/<distro> rewrites setup.sh with its own, which
    knows only the package it built: urdfdom leaves LD_LIBRARY_PATH and every node
    that parses a URDF aborts. This happened once (on Humble); it must not again."""
    assert not re.search(r'--install-base\s+/opt/ros/', CODE)
    # ...and the build verifies it, rather than trusting this test alone.
    assert 'colcon_core' in CODE and '/opt/ros/${ROS_DISTRO}/setup.sh' in CODE
    assert 'liburdf_xml_parser.so' in CODE


def test_layer_follows_the_base_image_distro():
    """One Dockerfile for Humble (run_dev.sh) and Jazzy (Isaac ROS CLI): no distro is
    written into what Docker runs, and a base without ROS_DISTRO fails the build."""
    for distro in ('humble', 'jazzy'):
        assert distro not in CODE, distro
    assert step_index('no usable ROS_DISTRO') < step_index('apt-get install')
    # The Jazzy base's unsigned Yarn source fails the second apt-get update (11/23).
    assert step_index('dl.yarnpkg.com') < step_index('apt-get update')
    for patch in ('cumotion_ik.py', 'curobo_compat.py', 'world_clear.py'):
        text = (DOCKER / 'patches' / patch).read_text()
        assert 'from ros_site import package_dir' in text and '/opt/ros/' not in text, patch
    assert step_index('patches/ros_site.py') < step_index('curobo_compat.py')


def test_ros_packages_come_from_one_sync():
    """The base's ROS packages are older than what apt installs here; mixing the two
    killed move_group and ros2_control_node with undefined symbols (11/30)."""
    install = STEPS[step_index('isaac-ros-cumotion ')]
    assert install.index('--only-upgrade') < install.index('isaac-ros-cumotion ')
    # Not declared by isaac_ros_cumotion 4.0, imported by its planner node.
    assert 'isaac-manipulator-ros-python-utils' in install
    last_install = max(i for i, step in enumerate(STEPS) if 'apt-get install' in step)
    check = step_index('ldd -r')
    assert check > last_install
    assert 'undefined symbol' in STEPS[check] and 'exit 1' in STEPS[check]
    assert "find_spec('isaac_manipulator_ros_python_utils')" in STEPS[check]


def test_a_fresh_clone_cannot_ship_an_empty_image():
    """docker/bundles and docker/driver_msgs are gitignored; building without
    running make_bundles.sh first must fail, not produce an image missing them."""
    assert 'No model bundles: run docker/make_bundles.sh' in DOCKERFILE
    assert 'driver_msgs is empty: run docker/make_bundles.sh' in DOCKERFILE
    gitignore = (DOCKER.parent / '.gitignore').read_text()
    for staged in ('docker/bundles/*', 'docker/driver_msgs/*'):
        assert staged in gitignore


def test_make_bundles_stages_everything_the_image_copies():
    script = (DOCKER / 'make_bundles.sh').read_text()
    copied = {step.split()[1] for step in STEPS if step.startswith('COPY ')}
    assert {'bundles', 'driver_msgs'} <= copied
    assert 'bundles/${model}' in script and 'driver_msgs/rby1_msgs' in script


def test_frequently_changed_layers_sit_after_the_kernel_build():
    """Editing a patch or restaging bundles must not cost the ~3 min kernel compile."""
    kernels = step_index('curobo.curobolib')
    for later in ('cumotion_ik.py', 'world_clear.py', 'COPY driver_msgs', 'COPY bundles'):
        assert step_index(later) > kernels, later


def test_every_patch_the_image_runs_is_in_the_context():
    for patch in re.findall(r'patches/(\w+\.py)', CODE):
        assert (DOCKER / 'patches' / patch).is_file(), patch


def test_world_clearing_patch_covers_all_three_sites():
    """A removed obstacle stayed in cuMotion's world until restart (0/5 plans);
    the fix needs all three edits, and must not lose the ground plane."""
    patch = (DOCKER / 'patches' / 'world_clear.py').read_text()
    assert 'world_clear.py' in CODE
    for site in ("NODE,", "MESH,", "PRIMITIVE,"):
        assert site in patch, site
    assert "if moveit_objects is not None" in patch
    assert 'self.__add_ground_plane' in patch and 'dims=[2.0, 2.0, 0.1]' in patch


def test_isaac_ros_cli_chains_this_layer():
    """Jazzy builds through the Isaac ROS CLI: its workspace config adds the cumotion key,
    and the search dirs reach this folder without losing the CLI's own Dockerfiles."""
    config = (DOCKER / 'isaac-ros-cli' / 'config.yaml').read_text()
    assert re.search(r'additional_image_keys:\s*\n\s*-\s*cumotion\b', config)
    search = (DOCKER / 'isaac-ros-cli' / 'isaac_ros_common-config').read_text()
    line = next(l for l in search.splitlines() if l.startswith('CONFIG_DOCKER_SEARCH_DIRS='))
    assert '${ISAAC_ROS_WS}/src/rby1_isaac_ros/docker' in line
    assert '/etc/isaac-ros-cli/docker' in line


def test_jazzy_base_is_the_prebuilt_ngc_image_of_the_installed_cli():
    """The base comes from NGC, tagged by the CLI's hash of its own Dockerfiles. A CLI
    upgrade that changes them must fail here, not silently keep an outdated base."""
    base = (DOCKER / 'Dockerfile.noble').read_text()
    tag = re.search(r'^FROM nvcr\.io/nvidia/isaac/ros:noble-ros2_jazzy_([0-9a-f]{32})-\$\{PLATFORM\}$',
                    base, re.M)
    assert tag, 'Dockerfile.noble must only pull the NGC base'
    assert len(instructions(base)) == 2  # ARG PLATFORM, FROM: nothing built on top here
    # Jazzy is already in that image: the ros2_jazzy key must add nothing.
    assert instructions((DOCKER / 'Dockerfile.ros2_jazzy').read_text()) == [
        'ARG BASE_IMAGE', 'FROM ${BASE_IMAGE}']
    # The CLI turns a key into a buildx bake target name, which may not contain '.'.
    for dockerfile in DOCKER.glob('Dockerfile.*'):
        assert '.' not in dockerfile.name.partition('.')[2], dockerfile.name
    cli = Path('/etc/isaac-ros-cli/docker')
    if not (cli / 'Dockerfile.noble').is_file():
        pytest.skip('Isaac ROS CLI is not installed here')
    # build_image_layers.ImageBuildPlan.md5hash: md5 of `md5sum` lines, sorted by image key.
    listing = ''.join(f'{hashlib.md5((cli / name).read_bytes()).hexdigest()}  {name}\n'
                      for name in ('Dockerfile.noble', 'Dockerfile.ros2_jazzy'))
    assert tag.group(1) == hashlib.md5(listing.encode()).hexdigest(), (
        'the installed CLI changed its base Dockerfiles; update the tag in '
        'docker/Dockerfile.noble')


def test_container_shells_source_the_workspace():
    """Entering the container should be enough to `ros2 run rby1_cumotion ...`."""
    assert '/etc/bash.bashrc' in CODE
    assert 'install/setup.bash' in CODE
