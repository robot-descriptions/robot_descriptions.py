# SPDX-License-Identifier: Apache-2.0

"""Git utility functions to clone model repositories."""

from dataclasses import dataclass
from typing import Dict


@dataclass
class Repository:
    """Remote git repository.

    Attributes:
        cache_path: Path to clone the repository to in the local cache. It
            can have sub-directories, in which case the last one should be
            the package name that URDF ``package://`` URIs refer to.
        commit: Commit ID or tag to checkout after cloning.
        url: URL to the remote git repository.
    """

    cache_path: str
    commit: str
    url: str


REPOSITORIES: Dict[str, Repository] = {
    "ability-hand-api": Repository(
        url="https://github.com/psyonicinc/ability-hand-api.git",
        commit="89407424edfc22faceaedcd7c3ea2b7947cbbb2c",
        cache_path="ability_hand_api",
    ),
    "aero-hand-open": Repository(
        url="https://github.com/TetherIA/aero-hand-open.git",
        commit="ad7d4fc4078ceedfeefbf27aa5f058b622e18521",
        cache_path="aero_hand_open",
    ),
    "anymal_b_simple_description": Repository(
        url="https://github.com/ANYbotics/anymal_b_simple_description.git",
        commit="988b5df22b84761bdf08111b1c2ccc883793f456",
        cache_path="anymal_b_simple_description",
    ),
    "anymal_c_simple_description": Repository(
        url="https://github.com/ANYbotics/anymal_c_simple_description.git",
        commit="f160b8f7fed840c47a6febe8e2bc78b32bf43a68",
        cache_path="anymal_c_simple_description",
    ),
    "anymal_d_simple_description": Repository(
        url="https://github.com/ANYbotics/anymal_d_simple_description.git",
        commit="6adc14720aab583613975e5a9d6d4fa3cfcdd081",
        cache_path="anymal_d_simple_description",
    ),
    "bambot": Repository(
        url="https://github.com/timqian/bambot.git",
        commit="04d902653794f9f72eeabb09ec90a9af8e397c5b",
        cache_path="bambot",
    ),
    "baxter_common": Repository(
        url="https://github.com/RethinkRobotics/baxter_common.git",
        commit="6c4b0f375fe4e356a3b12df26ef7c0d5e58df86e",  # v1.2.0
        cache_path="baxter_common",
    ),
    "berkeley_humanoid_description": Repository(
        url="https://github.com/HybridRobotics/berkeley_humanoid_description",
        commit="d0d13d3f81d795480e25ed1910eaf83d5f0a1d0b",
        cache_path="berkeley_humanoid_description",
    ),
    "bhand_model": Repository(
        url="https://github.com/jhu-lcsr-attic/bhand_model.git",
        commit="937f4186d6458bd682a7dae825fb6f4efe56ec69",
        cache_path="bhand_model",
    ),
    "booster_gym": Repository(
        url="https://github.com/BoosterRobotics/booster_gym.git",
        commit="687a33d08b08875fe45dc8d91b54db83766df8b9",
        cache_path="booster_gym",
    ),
    "bullet3": Repository(
        url="https://github.com/bulletphysics/bullet3.git",
        commit="7dee3436e747958e7088dfdcea0e4ae031ce619e",
        cache_path="bullet3",
    ),
    "bxi_robot_models": Repository(
        url="https://github.com/bxirobotics/robot_models.git",
        commit="eabe24ce937f8e633077a163b883e92e8996c36e",
        cache_path="bxi_robot_models",
    ),
    "cassie_description": Repository(
        url="https://github.com/robot-descriptions/cassie_description",
        commit="81a2d8bbd77201cc974afb127adda4e2857a6dbf",
        cache_path="cassie_description",
    ),
    "cassie_mj_description": Repository(
        url="https://github.com/rohanpsingh/cassie_mj_description.git",
        commit="fcc3775453e4da6797cd4eacd3d8321d9906755a",
        cache_path="cassie_mj_description",
    ),
    "cookie_description": Repository(
        url="https://codeberg.org/upkie/cookie_description.git",
        commit="564352e35a0aba0d5e239d4341b851231175dbdc",
        cache_path="cookie_description",
    ),
    "differentiable-robot-model": Repository(
        url="https://github.com/facebookresearch/differentiable-robot-model",
        commit="d7bd1b3b8ef1d6dabe9b68474a622185c510e112",
        cache_path="differentiable-robot-model",
    ),
    "draco3_description": Repository(
        url="https://github.com/shbang91/draco3_description.git",
        commit="5afd19733d7b3e9f1135ba93e0aad90ed1a24cc7",
        cache_path="draco3_description",
    ),
    "drake": Repository(
        url="https://github.com/RobotLocomotion/drake.git",
        commit="7abea0556ede980a5077fe1a8cfbae59b57c7c27",
        cache_path="drake",
    ),
    "drake_models": Repository(
        url="https://github.com/RobotLocomotion/models.git",
        # NB: from 9b274a2570ddefc4140e4b98bcf248003289b870 onward, obj meshes
        # for the iiwa14_description are converted to glTF in this repo, which
        # PyBullet does not load ("invalid mesh filename extension 'gltf'")
        commit="d0fe1a427a6bd39040ff3a77aaf6ddcc4d62a8fe",
        cache_path="drake_models",
    ),
    "eDO_description": Repository(
        url="https://github.com/ianathompson/eDO_description.git",
        commit="17b3f92f834746106d6a4befaab8eeab3ac248e6",
        cache_path="edo_sim",  # match package name
    ),
    "epfl-lasa": Repository(
        url="https://github.com/epfl-lasa/iiwa_ros.git",
        commit="9d2b99f1c62e1dd57c9c351958206a7ee5066785",
        cache_path="iiwa_description",  # match package name
    ),
    "ergocub-software": Repository(
        url="https://github.com/icub-tech-iit/ergocub-software.git",
        commit="v0.7.7",
        cache_path="ergocub-software",
    ),
    "example-robot-data": Repository(
        url="https://github.com/Gepetto/example-robot-data.git",
        commit="d0d9098d752014aec3725b07766962acf06c5418",  # v4.0.9
        cache_path="example-robot-data",
    ),
    "fanuc_m710ic_description": Repository(
        url="https://github.com/"
        "robot-descriptions/fanuc_m710ic_description.git",
        commit="d12af44559cd7e46f7afd513237f159f82f8402e",
        cache_path="fanuc_m710ic_description",
    ),
    "flexiv_description": Repository(
        url="https://github.com/flexivrobotics/flexiv_description.git",
        commit="d0ece5a5d2c5e434b57e21506d4c0e8659438991",
        cache_path="flexiv_description",
    ),
    "franka_description": Repository(
        url="https://github.com/frankarobotics/franka_description.git",
        commit="7aeeddc449edf8d62b594f9e36a81da53e7796f9",
        cache_path="franka_description",
    ),
    "GalaxeaManipSim": Repository(
        url="https://github.com/OpenGalaxea/GalaxeaManipSim.git",
        commit="abe7f5161eeaa150e6eaffdf443af5df7f23f356",
        cache_path="galaxea_sim",  # match package name
    ),
    "gb_robot_models": Repository(
        url="https://github.com/gbionics/gb-robot-models.git",
        commit="ae990f38968c2ae29caee88851f9153168630b8f",  # v0.1.0
        cache_path="gb_robot_models",
    ),
    "GingerURDF": Repository(
        url="https://github.com/Rayckey/GingerURDF.git",
        commit="6a1307cd0ee2b77c82f8839cdce3a2e2eed2bd8f",
        cache_path="gingerurdf",  # match package name
    ),
    "gym-pybullet-drones": Repository(
        url="https://github.com/utiasDSL/gym-pybullet-drones.git",
        commit="2c2470c2043eb4cf474d9af2681c9fa10f2d0e2f",
        cache_path="gym-pybullet-drones",
    ),
    "halodi-robot-models": Repository(
        url="https://github.com/robot-descriptions/halodi-robot-models.git",
        commit="5d1d5eb3c15c9979f94b9611142158b9d80127ba",
        cache_path="halodi-robot-models",
    ),
    "hsrb_common": Repository(
        url="https://github.com/hsr-project/hsrb_common.git",
        commit="5ad6946064b6031a2dd90be926e4d9b77f84d785",
        cache_path="hsrb_common",
    ),
    "i2rt": Repository(
        url="https://github.com/i2rt-robotics/i2rt",
        commit="120c3c81400171174604e503943f8d1ebc891058",
        cache_path="i2rt",
    ),
    "icub-models": Repository(
        url="https://github.com/robotology/icub-models.git",
        commit="v1.25.0",
        cache_path="icub-models",
    ),
    "jaxon_description": Repository(
        url="https://github.com/robot-descriptions/jaxon_description.git",
        commit="4a0cb7a4a737864312f8d6e3f89823a741539bfc",
        cache_path="jaxon_description",
    ),
    "jvrc_description": Repository(
        url="https://github.com/jrl-umi3218/jvrc_description.git",
        commit="9ff8efbc7043459a8f0892662bd030d8020fb682",
        cache_path="jvrc_description",
    ),
    "jvrc_mj_description": Repository(
        url="https://github.com/isri-aist/jvrc_mj_description.git",
        commit="0f0ce7daefdd66c54e0909a6bf2c22154844f5f3",
        cache_path="jvrc_mj_description",
    ),
    "LEAP_Hand_Sim": Repository(
        url="https://github.com/leap-hand/LEAP_Hand_Sim.git",
        commit="150bc3d4b61fd6619193ba5a8ef209f3609ced89",
        cache_path="LEAP_Hand_Sim",
    ),
    "kinova_mj_description": Repository(
        url="https://github.com/mathieu-celerier/kinova_mj_description.git",
        commit="cee556b0a438e6904634a90826d4e8d2e005cd1f",
        cache_path="kinova_mj_description",
    ),
    "kinova-ros": Repository(
        url="https://github.com/Kinovarobotics/kinova-ros.git",
        commit="924781d3dfe241b2b94b3c72a804b80d3658cf02",
        cache_path="kinova-ros",
    ),
    "limxdynamics_robot-description": Repository(
        url="https://github.com/limxdynamics/robot-description.git",
        commit="a097533372a08298d45af391cbdfc2fd2dc3da6f",
        # TODO: allow cache path with sub-directories; here we want the
        # "robot_description" as last directory name, to match the package path
        # in URDF descriptions so that Bullet loads them successfully
        cache_path="robot_description",
    ),
    "microban": Repository(
        url="https://github.com/Rhoban/microban.git",
        commit="d0a128d180ecfce69eaaf31b295a0fce31280bfd",
        cache_path="microban",
    ),
    "mini_cheetah_urdf": Repository(
        url="https://github.com/Derek-TH-Wang/mini_cheetah_urdf.git",
        commit="1988bceb26e81f28594a16e7d5e6abe5cbb27ace",
        cache_path="mini_cheetah_urdf",
    ),
    "mujoco": Repository(
        url="https://github.com/google-deepmind/mujoco.git",
        commit="ad0dc0de5e10a075a2c65be629e9a8d557d383a6",
        cache_path="mujoco",
    ),
    "mujoco_menagerie": Repository(
        url="https://github.com/deepmind/mujoco_menagerie.git",
        commit="feadf76d42f8a2162426f7d226a3b539556b3bf5",
        cache_path="mujoco_menagerie",
    ),
    "nao_robot": Repository(
        url="https://github.com/ros-naoqi/nao_robot.git",
        commit="67476469a1371b00b17538eb6ea336367ece7d44",
        cache_path="nao_robot",
    ),
    "nasa-urdf-robots": Repository(
        url="https://github.com/gkjohnson/nasa-urdf-robots.git",
        commit="54cdeb1dbfb529b79ae3185a53e24fce26e1b74b",
        cache_path="nasa-urdf-robots",
    ),
    "onshape-to-robot-examples": Repository(
        url="https://github.com/Rhoban/onshape-to-robot-examples.git",
        commit="911abb069c781e4c717c10643b975f55f7a64fe8",
        cache_path="onshape-to-robot-examples",
    ),
    "openarm_description": Repository(
        url="https://github.com/enactic/openarm_description.git",
        commit="206eb8a4cf2e5e564536b4f5366ef369843a4aa7",
        cache_path="openarm_description",
    ),
    "openarm_mujoco": Repository(
        url="https://github.com/enactic/openarm_mujoco.git",
        commit="a3c8a57ec15d385e3c1dbd3fd090ee486b7f258c",
        cache_path="openarm_mujoco",
    ),
    "pal_hey5": Repository(
        url="https://github.com/pal-robotics/pal_hey5.git",
        commit="344de441fa3c378573dd7f6e04dc7ec4f8cb0cab",
        cache_path="pal_hey5",
    ),
    "pal_urdf_utils": Repository(
        url="https://github.com/pal-robotics/pal_urdf_utils.git",
        commit="0c732ac5699f777754740bfec46cc618873766fe",
        cache_path="pal_urdf_utils",
    ),
    "pepper_description": Repository(
        url="https://github.com/jrl-umi3218/pepper_description.git",
        commit="cd9715bb5df7ad57445d953db7b1924255305944",
        cache_path="pepper_description",
    ),
    "Piper_ros": Repository(
        url="https://github.com/agilexrobotics/Piper_ros.git",
        commit="ac41fcbcdda598f01b51cf6175ed9a24d0dacadc",
        cache_path="Piper_ros",
    ),
    "pmb2_robot": Repository(
        url="https://github.com/pal-robotics/pmb2_robot.git",
        commit="e2c85c8a4564a16511fec4aa27f7362740bae170",
        cache_path="pmb2_robot",
    ),
    "poppy_ergo_jr_description": Repository(
        url="https://github.com/poppy-project/poppy_ergo_jr_description.git",
        commit="7eb32bd385afa11dea5e6a6b6a4a86a0243aaa2b",
        cache_path="poppy_ergo_jr_description",
    ),
    "poppy-humanoid": Repository(
        url="https://github.com/poppy-project/poppy-humanoid.git",
        commit="7e2d9c73c51d5868aeea4b2a9f4c6892d328c149",
        cache_path="poppy-humanoid",
    ),
    "poppy_torso_description": Repository(
        url="https://github.com/poppy-project/poppy_torso_description.git",
        commit="6beeec3d76fb72b7548cce7c73aad722f8884522",
        cache_path="poppy_torso_description",
    ),
    "rby1_description": Repository(
        url="https://github.com/uynitsuj/rby1_description.git",
        commit="e4c07203aa0a0d1b6b3b39da105cb00a77e2bc72",
        cache_path="rby1_description",
    ),
    "reachy_description": Repository(
        url="https://github.com/aubrune/reachy_description.git",
        commit="release-1.0.0",
        cache_path="reachy_description",
    ),
    "rhea_description": Repository(
        url="https://github.com/G-Levine/rhea_description.git",
        commit="1dc0f1abcf51b5d8a8f7ff8a548399ff0df1414f",
        cache_path="rhea_description",
    ),
    "robot-assets": Repository(
        url="https://github.com/ankurhanda/robot-assets.git",
        commit="12f1a3c89c9975194551afaed0dfae1e09fdb27c",
        cache_path="robot-assets",
    ),
    "roboschool": Repository(
        url="https://github.com/openai/roboschool.git",
        commit="1.0.49",
        cache_path="roboschool",
    ),
    "robotiq_arg85_description": Repository(
        url="https://github.com/a-price/robotiq_arg85_description.git",
        commit="a65190bdbb0666609fe7e8c3bb17341e09e81625",
        cache_path="robotiq_arg85_description",
    ),
    "robotiq_2f_85": Repository(
        url="https://github.com/nickswalker/robotiq-2f-85.git",
        commit="5f5178e69c130f1e7115c0eaccedb8e683f6de51",
        cache_path="robotiq-2f-85",
    ),
    "romeo_robot": Repository(
        url="https://github.com/ros-aldebaran/romeo_robot.git",
        commit="0.1.5",
        cache_path="romeo_robot",
    ),
    "ros2_kortex": Repository(
        url="https://github.com/Kinovarobotics/ros2_kortex.git",
        commit="ca433b079d672100cb1d42ee27049da548c08e2c",
        cache_path="ros2_kortex",
    ),
    "rtmros_nextage": Repository(
        url="https://github.com/tork-a/rtmros_nextage.git",
        commit="ac270fb969fa54abeb6863f9b388a9e20c1f14e0",
        cache_path="rtmros_nextage",
    ),
    "sigmaban_urdf": Repository(
        url="https://github.com/Rhoban/sigmaban_urdf.git",
        commit="d5d023fd35800d00d7647000bce8602617a4960d",
        cache_path="sigmaban_urdf",
    ),
    "simple_humanoid_description": Repository(
        url="https://github.com/laas/simple_humanoid_description.git",
        commit="4e859aed7df3c29954c9cca2a1ecb94069f7cfce",
        cache_path="simple_humanoid_description",
    ),
    "SO-ARM-102": Repository(
        url="https://github.com/roboninecom/SO-ARM-102.git",
        commit="a62866a6d65efa4be7fd421e318ce8e649ac806a",
        cache_path="so_arm_102",
    ),
    "SO-ARM100": Repository(
        url="https://github.com/TheRobotStudio/SO-ARM100.git",
        commit="63eede5a636e548eb8f2854e558bd343c21db9f7",
        cache_path="SO-ARM100",
    ),
    "SO-ARM100-101-Parallel-Gripper": Repository(
        url="https://github.com/roboninecom/SO-ARM100-101-Parallel-Gripper.git",
        commit="ed44013818de822369d0f0c9461ae0c20a3e6bb8",
        cache_path="SO-ARM100-101-Parallel-Gripper",
    ),
    "spryped": Repository(
        url="https://github.com/bbokser/spryped.git",
        commit="f360a6b78667a4d97c86cad465ef8f4c9512462b",
        cache_path="spryped",
    ),
    "stretch_description": Repository(
        url="https://github.com/robot-descriptions/stretch_description.git",
        commit="4b838429fe4c5d9f2937efe698444bd68968f376",
        cache_path="stretch_description",
    ),
    "stretch_urdf": Repository(
        url="https://github.com/hello-robot/stretch_urdf.git",
        commit="1b7cbbce808c25465017ce0a53a4173fcf97b11c",
        cache_path="stretch_urdf",
    ),
    "stretch4_urdf": Repository(
        url="https://github.com/hello-robot/stretch4_urdf.git",
        commit="7b35e66a3d7e3863c7188e46e98c196dcdab2609",
        cache_path="stretch4_urdf",
    ),
    "talos-data": Repository(
        url="https://github.com/stack-of-tasks/talos-data.git",
        commit="77169405d6a48a5d3f3f75eb014209f375ff23b6",  # v2.0.0
        cache_path="talos_data",  # match package name
    ),
    "tiago_robot": Repository(
        url="https://github.com/pal-robotics/tiago_robot.git",
        commit="f1c33c92bdde7c1dd79f0c3e739e98a233dbd30b",
        cache_path="tiago_robot",
    ),
    "toddlerbot": Repository(
        url="https://github.com/hshi74/toddlerbot.git",
        commit="067f9dc4f50143e36334877b9395b9c5c29ee30c",
        cache_path="toddlerbot",
    ),
    "unitree_mujoco": Repository(
        url="https://github.com/unitreerobotics/unitree_mujoco.git",
        commit="f3300ff1bf0ab9efbea0162717353480d9b05d73",
        cache_path="unitree_mujoco",
    ),
    "unitree_ros": Repository(
        url="https://github.com/unitreerobotics/unitree_ros.git",
        commit="267182b8521c8d6a631bab1fe63836873237a525",
        cache_path="unitree_ros",
    ),
    # H2 requires a newer revision that also changes existing H1_2 collisions.
    "unitree_ros-h2": Repository(
        url="https://github.com/unitreerobotics/unitree_ros.git",
        commit="743b282fe037feace1e4a4b7e3439fbbdb16c4b6",
        cache_path="unitree_ros-h2",
    ),
    "Universal_Robots_ROS2_Description": Repository(
        url="https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git",
        commit="22f055da2fa7e2158254426107d1f257fd56aebb",
        cache_path="ur_description",
    ),
    "upkie_description": Repository(
        url="https://github.com/upkie/upkie_description.git",
        commit="19a91ce69cab6742c613cab104986e3f8a18d6a5",
        cache_path="upkie_description",
    ),
    "skydio_x2_description": Repository(
        url="https://github.com/lvjonok/skydio_x2_description.git",
        commit="9a6a057a055babaf47119fac42c361fffc189128",
        cache_path="skydio_x2_description",
    ),
    "Wiki-GRx-Models": Repository(
        url="https://github.com/FFTAI/Wiki-GRx-Models.git",
        commit="351245ac8fa4bf6f4b0c41556e1e6976a438bcef",
        cache_path="Wiki-GRx-Models",
    ),
    "Wiki-GRx-Models-FourierN1": Repository(
        url="https://github.com/FFTAI/Wiki-GRx-Models.git",
        commit="f8e683f00d1d99deb882deb9dfce6030095b466a",  # FourierN1 branch
        cache_path="Wiki-GRx-Models-FourierN1",
    ),
    "open_manipulator": Repository(
        url="https://github.com/ROBOTIS-GIT/open_manipulator.git",
        commit="bc555a9c41ebd7493dc945ddabc43fc649681b62",
        cache_path="open_manipulator",
    ),
    "xarm_ros2": Repository(
        url="https://github.com/xArm-Developer/xarm_ros2.git",
        commit="ac736c92b02de7ca7e0be6f737d77d46707464d8",
        cache_path="xarm_ros2",
    ),
    "luna_description": Repository(
        url="https://github.com/limxdynamics/luna-description.git",
        commit="21608d34151fdedfd3c2b6fc03d1e2ba22e503a1",
        cache_path="luna_description",
    ),
    "humanoid_description": Repository(
        url="https://github.com/limxdynamics/humanoid-description.git",
        commit="97b2174054103f9f7085ec1e3533972e4d0f2a50",
        cache_path="humanoid_description",
    ),
    "tron1_robot_description": Repository(
        url="https://github.com/limxdynamics/tron1-robot-description.git",
        commit="5b97add1f3b461c9ed26ff2ff2f5025cc6ee4316",
        # The last directory matches the package name in URDF mesh URIs
        # (package://robot_description/...), so that Bullet and Pinocchio can
        # resolve them
        cache_path="tron1_robot_description/robot_description",
    ),
    "tron2_robot_description": Repository(
        url="https://github.com/limxdynamics/tron2-robot-description.git",
        commit="d81d2a83a3c718bc68deca4e8804fdc984dc34f7",
        # The URDFs reference meshes as package://robot_description/...
        cache_path="tron2_robot_description/robot_description",
    ),
}
