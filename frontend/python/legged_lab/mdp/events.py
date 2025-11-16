"""Custom event functions for legged lab environments."""

# import torch
# from isaaclab.envs import ManagerBasedEnv
# from isaaclab.managers import SceneEntityCfg
# from isaaclab.utils import math_utils

# def randomize_rigid_body_inertia(
#     env: ManagerBasedEnv,
#     env_ids: torch.Tensor | None,
#     asset_cfg: SceneEntityCfg,
#     inertia_scale_range: tuple[float, float] = (0.8, 1.2),
#     operation: str = "scale",
#     distribution: str = "uniform",
# ):
#     """Randomize the inertia tensor of rigid bodies by scaling or adding random values.

#     This function allows direct randomization of the inertia tensor, which affects how
#     the body responds to rotational forces. This is more comprehensive than just scaling
#     with mass changes, as it can account for changes in mass distribution.

#     Args:
#         env: The environment instance.
#         env_ids: Environment indices to randomize. If None, randomizes all environments.
#         asset_cfg: Configuration for the asset to randomize.
#         inertia_scale_range: Range for scaling the inertia tensor components.
#         operation: Operation to perform ("scale", "add", or "abs").
#         distribution: Distribution type ("uniform", "log_uniform", or "gaussian").
#     """
#     # Extract the used quantities
#     asset = env.scene[asset_cfg.name]

#     # Resolve environment ids
#     if env_ids is None:
#         env_ids = torch.arange(env.scene.num_envs, device="cpu")
#     else:
#         env_ids = env_ids.cpu()

#     # Resolve body indices
#     if asset_cfg.body_ids == slice(None):
#         body_ids = torch.arange(asset.num_bodies, dtype=torch.int, device="cpu")
#     else:
#         body_ids = torch.tensor(asset_cfg.body_ids, dtype=torch.int, device="cpu")

#     # Get current inertia tensors
#     inertias = asset.root_physx_view.get_inertias().clone()

#     # Apply randomization on default values to avoid cumulative effects
#     inertias[env_ids[:, None], body_ids] = asset.data.default_inertia[env_ids[:, None], body_ids].clone()

#     # Sample random values for each inertia component
#     if distribution == "uniform":
#         rand_values = math_utils.sample_uniform(
#             torch.tensor(inertia_scale_range[0], device="cpu"),
#             torch.tensor(inertia_scale_range[1], device="cpu"),
#             (len(env_ids), len(body_ids), 9),
#             device="cpu"
#         )
#     elif distribution == "log_uniform":
#         rand_values = math_utils.sample_log_uniform(
#             torch.tensor(inertia_scale_range[0], device="cpu"),
#             torch.tensor(inertia_scale_range[1], device="cpu"),
#             (len(env_ids), len(body_ids), 9),
#             device="cpu"
#         )
#     elif distribution == "gaussian":
#         rand_values = math_utils.sample_gaussian(
#             torch.tensor(1.0, device="cpu"),
#             torch.tensor((inertia_scale_range[1] - inertia_scale_range[0]) / 6.0, device="cpu"),
#             (len(env_ids), len(body_ids), 9),
#             device="cpu"
#         )
#     else:
#         raise ValueError(f"Unknown distribution: {distribution}")

#     # Apply operation
#     if operation == "scale":
#         inertias[env_ids[:, None], body_ids] *= rand_values
#     elif operation == "add":
#         inertias[env_ids[:, None], body_ids] += rand_values
#     elif operation == "abs":
#         inertias[env_ids[:, None], body_ids] = torch.abs(rand_values)
#     else:
#         raise ValueError(f"Unknown operation: {operation}")

#     # Ensure inertia tensors remain positive definite (diagonal elements > 0)
#     # This is important for physical validity
#     for i in range(9):
#         if i in [0, 4, 8]:  # Diagonal elements (Ixx, Iyy, Izz)
#             inertias[env_ids[:, None], body_ids, i] = torch.clamp(
#                 inertias[env_ids[:, None], body_ids, i], min=1e-6
#             )

#     # Set the new inertia tensors
#     asset.root_physx_view.set_inertias(inertias, env_ids)
