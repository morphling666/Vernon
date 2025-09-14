from legged_lab.envs.base.base_env import BaseEnv
from legged_lab.envs.base.base_env_config import BaseEnvCfg, BaseAgentCfg
from legged_lab.envs.h1.h1_config import H1FlatEnvCfg, H1RoughEnvCfg, H1FlatAgentCfg, H1RoughAgentCfg
from legged_lab.envs.g1.g1_config import G1FlatEnvCfg, G1RoughEnvCfg, G1FlatAgentCfg, G1RoughAgentCfg
from legged_lab.envs.gr2.gr2_config import GR2FlatEnvCfg, GR2RoughEnvCfg, GR2FlatAgentCfg, GR2RoughAgentCfg
from legged_lab.envs.anymal_d.anymal_d_config import AnymalDFlatEnvCfg, AnymalDRoughEnvCfg, AnymalDFlatAgentCfg, AnymalDRoughAgentCfg
from legged_lab.envs.riolu.riolu_config import RioluFlatEnvCfg, RioluRoughEnvCfg, RioluFlatAgentCfg, RioluRoughAgentCfg
from legged_lab.envs.riolu_humanoid.riolu_humanoid_config import RioluHumanoidFlatEnvCfg, RioluHumanoidRoughEnvCfg, RioluHumanoidFlatAgentCfg, RioluHumanoidRoughAgentCfg
from legged_lab.envs.riolu_humanoid_light.riolu_humanoid_light_config import RioluHumanoidLightFlatEnvCfg, RioluHumanoidLightRoughEnvCfg, RioluHumanoidLightFlatAgentCfg, RioluHumanoidLightRoughAgentCfg
from legged_lab.envs.riolu_humanoid_light.riolu_humanoid_light_phase_config import RioluHumanoidLightPhaseFlatEnvCfg, RioluHumanoidLightPhaseRoughEnvCfg, RioluHumanoidLightPhaseFlatAgentCfg, RioluHumanoidLightPhaseRoughAgentCfg
from legged_lab.envs.riolu_humanoid_metal_foot.riolu_humanoid_metal_foot_config import RioluHumanoidMetalFootFlatEnvCfg, RioluHumanoidMetalFootRoughEnvCfg, RioluHumanoidMetalFootFlatAgentCfg, RioluHumanoidMetalFootRoughAgentCfg
from legged_lab.envs.riolu_humanoid_v1.riolu_humanoid_v1_config import RioluHumanoidV1FlatEnvCfg, RioluHumanoidV1RoughEnvCfg, RioluHumanoidV1FlatAgentCfg, RioluHumanoidV1RoughAgentCfg
from legged_lab.envs.riolu_humanoid_v1.riolu_humanoid_v1_light_config import RioluHumanoidV1LightFlatEnvCfg, RioluHumanoidV1LightRoughEnvCfg, RioluHumanoidV1LightFlatAgentCfg, RioluHumanoidV1LightRoughAgentCfg
from legged_lab.envs.mudkip.mudkip_config import MudkipFlatEnvCfg, MudkipRoughEnvCfg, MudkipFlatAgentCfg, MudkipRoughAgentCfg
from legged_lab.utils.task_registry import task_registry

task_registry.register("h1_flat", BaseEnv, H1FlatEnvCfg(), H1FlatAgentCfg())
task_registry.register("h1_rough", BaseEnv, H1RoughEnvCfg(), H1RoughAgentCfg())
task_registry.register("g1_flat", BaseEnv, G1FlatEnvCfg(), G1FlatAgentCfg())
task_registry.register("g1_rough", BaseEnv, G1RoughEnvCfg(), G1RoughAgentCfg())
task_registry.register("gr2_flat", BaseEnv, GR2FlatEnvCfg(), GR2FlatAgentCfg())
task_registry.register("gr2_rough", BaseEnv, GR2RoughEnvCfg(),
                       GR2RoughAgentCfg())
task_registry.register("anymal_d_flat", BaseEnv, AnymalDFlatEnvCfg(),
                       AnymalDFlatAgentCfg())
task_registry.register("anymal_d_rough", BaseEnv, AnymalDRoughEnvCfg(),
                       AnymalDRoughAgentCfg())
task_registry.register("riolu_flat", BaseEnv, RioluFlatEnvCfg(),
                       RioluFlatAgentCfg())
task_registry.register("riolu_rough", BaseEnv, RioluRoughEnvCfg(),
                       RioluRoughAgentCfg())
task_registry.register("riolu_humanoid_flat", BaseEnv,
                       RioluHumanoidFlatEnvCfg(), RioluHumanoidFlatAgentCfg())
task_registry.register("riolu_humanoid_rough", BaseEnv,
                       RioluHumanoidRoughEnvCfg(), RioluHumanoidRoughAgentCfg())
task_registry.register("riolu_humanoid_light_flat", BaseEnv,
                       RioluHumanoidLightFlatEnvCfg(),
                       RioluHumanoidLightFlatAgentCfg())
task_registry.register("riolu_humanoid_light_rough", BaseEnv,
                       RioluHumanoidLightRoughEnvCfg(),
                       RioluHumanoidLightRoughAgentCfg())
task_registry.register("riolu_humanoid_metal_foot_flat", BaseEnv,
                       RioluHumanoidMetalFootFlatEnvCfg(),
                       RioluHumanoidMetalFootFlatAgentCfg())
task_registry.register("riolu_humanoid_metal_foot_rough", BaseEnv,
                       RioluHumanoidMetalFootRoughEnvCfg(),
                       RioluHumanoidMetalFootRoughAgentCfg())
task_registry.register("riolu_humanoid_light_phase_flat", BaseEnv,
                       RioluHumanoidLightPhaseFlatEnvCfg(),
                       RioluHumanoidLightPhaseFlatAgentCfg())
task_registry.register("riolu_humanoid_light_phase_rough", BaseEnv,
                       RioluHumanoidLightPhaseRoughEnvCfg(),
                       RioluHumanoidLightPhaseRoughAgentCfg())
task_registry.register("riolu_humanoid_v1_flat", BaseEnv,
                       RioluHumanoidV1FlatEnvCfg(),
                       RioluHumanoidV1FlatAgentCfg())
task_registry.register("riolu_humanoid_v1_rough", BaseEnv,
                       RioluHumanoidV1RoughEnvCfg(),
                       RioluHumanoidV1RoughAgentCfg())
task_registry.register("riolu_humanoid_v1_light_flat", BaseEnv,
                       RioluHumanoidV1LightFlatEnvCfg(),
                       RioluHumanoidV1LightFlatAgentCfg())
task_registry.register("riolu_humanoid_v1_light_rough", BaseEnv,
                       RioluHumanoidV1LightRoughEnvCfg(),
                       RioluHumanoidV1LightRoughAgentCfg())
task_registry.register("mudkip_flat", BaseEnv, MudkipFlatEnvCfg(),
                       MudkipFlatAgentCfg())
task_registry.register("mudkip_rough", BaseEnv, MudkipRoughEnvCfg(),
                       MudkipRoughAgentCfg())
