"""Import native 3D models and directly cook authoring 3D scenes via libvcore.

Native runtime formats (``.gltf``, ``.glb``, ``.obj``) can be authored as
``*.model.json`` manifests for build-time cooking. Authoring 3D formats
(``.fbx``, ``.dae``, ``.stl``, ``.ply``, ``.3ds``, ``.blend``, and 40+ other
formats supported by ``assimp-py``, plus custom Python URDF/MJCF importers)
populate ``libvcore.ImportedScene`` directly and invoke C++ ``CookWriter`` to
emit ``<id>.vprefab`` + part artifacts with no intermediate ``.glb`` hop.
"""

from __future__ import annotations

import hashlib
import json
import struct
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from engine.assets.authoring import (
    AssetImportError,
    AuthoredWrites,
    destination_directory,
    json_bytes,
    validate_asset_id,
    within,
)
from scipy.spatial.transform import Rotation

MODEL_MANIFEST_VERSION = 1
MODEL_MANIFEST_SUFFIX = ".model.json"

# Formats natively imported by VernonModel C++ (`import/gltf_import.cpp` and
# `import/object_loader.cpp`).
NATIVE_MODEL_EXTENSIONS = frozenset({".gltf", ".glb", ".obj"})

# Authoring 3D formats directly cooked via Python -> ImportedScene -> CookWriter
# (built-in numpy parsers for .stl/.ply and assimp-py for 40+ DCC formats).
ASSIMP_MODEL_EXTENSIONS = frozenset(
    {
        ".fbx",
        ".dae",
        ".stl",
        ".ply",
        ".3ds",
        ".blend",
        ".x",
        ".lwo",
        ".lws",
        ".off",
        ".ac",
        ".ase",
        ".bvh",
        ".csm",
        ".dxf",
        ".ifc",
        ".iqm",
        ".md2",
        ".md3",
        ".md5mesh",
        ".mdl",
        ".nff",
        ".ogex",
        ".q3d",
        ".raw",
        ".smd",
        ".ter",
        ".x3d",
    }
)
DIRECT_COOK_MODEL_EXTENSIONS = ASSIMP_MODEL_EXTENSIONS
AUTHORING_MODEL_EXTENSIONS = ASSIMP_MODEL_EXTENSIONS
MODEL_EXTENSIONS = NATIVE_MODEL_EXTENSIONS | AUTHORING_MODEL_EXTENSIONS

_PLY_TYPE_MAP: dict[str, tuple[str, int]] = {
    "char": ("<i1", 1),
    "int8": ("<i1", 1),
    "uchar": ("<u1", 1),
    "uint8": ("<u1", 1),
    "short": ("<i2", 2),
    "int16": ("<i2", 2),
    "ushort": ("<u2", 2),
    "uint16": ("<u2", 2),
    "int": ("<i4", 4),
    "int32": ("<i4", 4),
    "uint": ("<u4", 4),
    "uint32": ("<u4", 4),
    "float": ("<f4", 4),
    "float32": ("<f4", 4),
    "double": ("<f8", 8),
    "float64": ("<f8", 8),
}


@dataclass(frozen=True)
class ModelImport:
    """One native 3D model to author under an asset root."""

    source: Path
    asset_id: str | None = None


@dataclass(frozen=True)
class CookedModelResult:
    asset_id: str
    prefab_path: Path
    outputs: tuple[Path, ...]


def _load_libvcore():
    from engine import libvcore

    return libvcore


def _read_stl(
    path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Read binary or ASCII STL into (positions, corner_points, normals)."""
    raw = path.read_bytes()
    if len(raw) >= 84:
        tri_count = struct.unpack_from("<I", raw, 80)[0]
        if 84 + tri_count * 50 == len(raw) and tri_count > 0:
            tri_dtype = np.dtype(
                [
                    ("normal", "<f4", (3,)),
                    ("v", "<f4", (3, 3)),
                    ("attr", "<u2"),
                ]
            )
            tris = np.frombuffer(
                raw, dtype=tri_dtype, count=tri_count, offset=84
            )
            positions = np.ascontiguousarray(
                tris["v"].reshape(-1, 3), dtype=np.float32
            )
            normals = np.repeat(tris["normal"], 3, axis=0).astype(
                np.float32, copy=False
            )
            norms = np.linalg.norm(normals, axis=1, keepdims=True)
            zero_mask = (norms < 1e-6).ravel()
            if np.any(zero_mask):
                e1 = tris["v"][:, 1] - tris["v"][:, 0]
                e2 = tris["v"][:, 2] - tris["v"][:, 0]
                face_n = np.cross(e1, e2)
                face_len = np.linalg.norm(face_n, axis=1, keepdims=True)
                face_n = np.divide(
                    face_n,
                    np.where(face_len > 1e-8, face_len, 1.0),
                )
                normals = np.where(
                    zero_mask[:, None],
                    np.repeat(face_n, 3, axis=0).astype(np.float32),
                    normals,
                )
            else:
                normals = normals / norms
            indices = np.arange(positions.shape[0], dtype=np.uint32)
            return positions, indices, np.ascontiguousarray(normals)

    text = raw.decode("utf-8", errors="replace")
    verts: list[tuple[float, float, float]] = []
    face_normals: list[tuple[float, float, float]] = []
    current_normal = (0.0, 0.0, 1.0)
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split()
        head = parts[0].lower()
        if head == "facet" and len(parts) >= 5 and parts[1].lower() == "normal":
            current_normal = (
                float(parts[2]),
                float(parts[3]),
                float(parts[4]),
            )
        elif head == "vertex" and len(parts) >= 4:
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            face_normals.append(current_normal)
    if not verts or len(verts) % 3 != 0:
        raise AssetImportError(
            f"STL file '{path.name}' contains no valid triangles."
        )
    positions = np.asarray(verts, dtype=np.float32)
    normals = np.asarray(face_normals, dtype=np.float32)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.where(norms > 1e-6, normals / np.maximum(norms, 1e-6), 0.0)
    indices = np.arange(positions.shape[0], dtype=np.uint32)
    return positions, indices, np.ascontiguousarray(normals, dtype=np.float32)


def _read_ply(
    path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None, np.ndarray | None]:
    """Read ASCII or binary little-endian PLY (positions, indices, normals,
    linear RGBA vertex colors)."""
    raw = path.read_bytes()
    marker = b"end_header\n"
    header_end = raw.find(marker)
    if header_end == -1:
        marker = b"end_header\r\n"
        header_end = raw.find(marker)
    if header_end == -1:
        raise AssetImportError(f"PLY file '{path.name}' is missing end_header.")

    header_lines = (
        raw[:header_end].decode("ascii", errors="strict").splitlines()
    )
    if not header_lines or header_lines[0].strip() != "ply":
        raise AssetImportError(f"'{path.name}' is not a valid PLY file.")

    fmt: str | None = None
    elements: list[tuple[str, int, list[tuple[str, ...]]]] = []
    for line in header_lines[1:]:
        parts = line.strip().split()
        if not parts or parts[0] == "comment":
            continue
        if parts[0] == "format":
            fmt = parts[1]
        elif parts[0] == "element":
            elements.append((parts[1], int(parts[2]), []))
        elif parts[0] == "property" and elements:
            elements[-1][2].append(tuple(parts[1:]))

    if fmt not in {"ascii", "binary_little_endian"}:
        raise AssetImportError(
            f"PLY format '{fmt}' in '{path.name}' is unsupported; expected "
            "ascii or binary_little_endian."
        )

    body = raw[header_end + len(marker) :]
    positions: np.ndarray | None = None
    normals: np.ndarray | None = None
    colors: np.ndarray | None = None
    tri_indices: list[tuple[int, int, int]] = []

    if fmt == "ascii":
        lines = [
            ln.strip()
            for ln in body.decode("utf-8", errors="replace").splitlines()
            if ln.strip()
        ]
        cursor = 0
        for elem_name, count, props in elements:
            if elem_name == "vertex":
                prop_names = [p[-1] for p in props]
                prop_types = [p[0] for p in props]
                rows = np.array(
                    [
                        [float(tok) for tok in lines[cursor + i].split()]
                        for i in range(count)
                    ],
                    dtype=np.float64,
                )
                cursor += count
                ix = prop_names.index("x")
                iy = prop_names.index("y")
                iz = prop_names.index("z")
                positions = np.ascontiguousarray(
                    rows[:, [ix, iy, iz]], dtype=np.float32
                )
                if all(k in prop_names for k in ("nx", "ny", "nz")):
                    normals = np.ascontiguousarray(
                        rows[
                            :,
                            [
                                prop_names.index("nx"),
                                prop_names.index("ny"),
                                prop_names.index("nz"),
                            ],
                        ],
                        dtype=np.float32,
                    )
                if all(k in prop_names for k in ("red", "green", "blue")):
                    ri = prop_names.index("red")
                    gi = prop_names.index("green")
                    bi = prop_names.index("blue")
                    rgb = rows[:, [ri, gi, bi]].astype(np.float32)
                    if prop_types[ri] in {"uchar", "uint8"}:
                        rgb /= 255.0
                    if "alpha" in prop_names:
                        ai = prop_names.index("alpha")
                        alpha = rows[:, [ai]].astype(np.float32)
                        if prop_types[ai] in {"uchar", "uint8"}:
                            alpha /= 255.0
                    else:
                        alpha = np.ones((count, 1), dtype=np.float32)
                    colors = np.ascontiguousarray(
                        np.hstack([rgb, alpha]), dtype=np.float32
                    )
            elif elem_name == "face":
                for i in range(count):
                    toks = lines[cursor + i].split()
                    n = int(toks[0])
                    verts = [int(t) for t in toks[1 : 1 + n]]
                    for k in range(1, n - 1):
                        tri_indices.append((verts[0], verts[k], verts[k + 1]))
                cursor += count
            else:
                cursor += count
    else:
        offset = 0
        for elem_name, count, props in elements:
            if elem_name == "vertex":
                fields = []
                prop_types_map: dict[str, str] = {}
                for prop in props:
                    if prop[0] == "list":
                        raise AssetImportError(
                            "List properties on PLY vertices are unsupported."
                        )
                    dt, _ = _PLY_TYPE_MAP[prop[0]]
                    fields.append((prop[1], dt))
                    prop_types_map[prop[1]] = prop[0]
                v_dtype = np.dtype(fields)
                v_arr = np.frombuffer(
                    body, dtype=v_dtype, count=count, offset=offset
                )
                offset += count * v_dtype.itemsize
                positions = np.ascontiguousarray(
                    np.column_stack([v_arr["x"], v_arr["y"], v_arr["z"]]),
                    dtype=np.float32,
                )
                names = set(v_arr.dtype.names or ())
                if {"nx", "ny", "nz"} <= names:
                    normals = np.ascontiguousarray(
                        np.column_stack(
                            [v_arr["nx"], v_arr["ny"], v_arr["nz"]]
                        ),
                        dtype=np.float32,
                    )
                if {"red", "green", "blue"} <= names:
                    rgb = np.column_stack(
                        [v_arr["red"], v_arr["green"], v_arr["blue"]]
                    ).astype(np.float32)
                    if prop_types_map["red"] in {"uchar", "uint8"}:
                        rgb /= 255.0
                    if "alpha" in names:
                        alpha = v_arr["alpha"].astype(np.float32)[:, None]
                        if prop_types_map["alpha"] in {"uchar", "uint8"}:
                            alpha /= 255.0
                    else:
                        alpha = np.ones((count, 1), dtype=np.float32)
                    colors = np.ascontiguousarray(
                        np.hstack([rgb, alpha]), dtype=np.float32
                    )
            elif elem_name == "face":
                list_prop = next((p for p in props if p[0] == "list"), None)
                if list_prop is None:
                    raise AssetImportError(
                        "PLY face element has no vertex_indices list property."
                    )
                cnt_dt, cnt_sz = _PLY_TYPE_MAP[list_prop[1]]
                idx_dt, idx_sz = _PLY_TYPE_MAP[list_prop[2]]
                for _ in range(count):
                    cnt_arr = np.frombuffer(
                        body, dtype=cnt_dt, count=1, offset=offset
                    )
                    n = int(cnt_arr[0])
                    offset += cnt_sz
                    verts = np.frombuffer(
                        body, dtype=idx_dt, count=n, offset=offset
                    )
                    offset += n * idx_sz
                    for k in range(1, n - 1):
                        tri_indices.append(
                            (int(verts[0]), int(verts[k]), int(verts[k + 1]))
                        )
            else:
                for _ in range(count):
                    for prop in props:
                        if prop[0] == "list":
                            cnt_dt, cnt_sz = _PLY_TYPE_MAP[prop[1]]
                            _, item_sz = _PLY_TYPE_MAP[prop[2]]
                            n = int(
                                np.frombuffer(
                                    body, dtype=cnt_dt, count=1, offset=offset
                                )[0]
                            )
                            offset += cnt_sz + n * item_sz
                        else:
                            _, sz = _PLY_TYPE_MAP[prop[0]]
                            offset += sz

    if positions is None or not tri_indices:
        raise AssetImportError(
            f"PLY file '{path.name}' contains no triangle mesh."
        )
    indices = np.asarray(tri_indices, dtype=np.uint32).reshape(-1)
    return positions, indices, normals, colors


def _blinn_phong_roughness(exponent: float) -> float:
    """Match Vernon C++ `render::material::blinnPhongRoughness`."""
    return float((2.0 / (max(float(exponent), 0.0) + 2.0)) ** 0.25)


def _decompose_matrix4(
    matrix: object,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Decompose a 4x4 row-major Assimp node transform into
    `(translation, quaternion_xyzw, scale)` suitable for `ImportedNode`."""
    mat = np.asarray(matrix, dtype=np.float64)
    if mat.shape != (4, 4) or not np.all(np.isfinite(mat)):
        return (
            np.zeros(3, dtype=np.float64),
            np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
            np.ones(3, dtype=np.float64),
        )
    translation = np.ascontiguousarray(mat[:3, 3], dtype=np.float64)
    linear = mat[:3, :3]
    scale = np.linalg.norm(linear, axis=0)
    scale = np.where(scale < 1e-6, 1.0, scale)
    rot_raw = linear / scale[None, :]
    if float(np.linalg.det(rot_raw)) < 0.0:
        scale[2] = -scale[2]
        rot_raw[:, 2] = -rot_raw[:, 2]
    u, _, vt = np.linalg.svd(rot_raw)
    rot = u @ vt
    if float(np.linalg.det(rot)) < 0.0:
        u[:, -1] = -u[:, -1]
        rot = u @ vt
    quat_xyzw = np.ascontiguousarray(
        Rotation.from_matrix(rot).as_quat(), dtype=np.float64
    )
    return translation, quat_xyzw, np.ascontiguousarray(scale, dtype=np.float64)


def _resolve_assimp_texture(
    base_dir: Path, raw_path: str, content: str, libvcore
):
    """Resolve an Assimp texture reference to an existing file on disk."""
    if not raw_path or raw_path.startswith("*"):
        return None
    normalized = raw_path.replace("\\", "/")
    rel = Path(normalized)
    candidates: list[Path] = []
    if not rel.is_absolute():
        candidates.append((base_dir / rel).resolve())
    candidates.append((base_dir / rel.name).resolve())
    candidates.append((base_dir / "textures" / rel.name).resolve())
    candidates.append((base_dir.parent / "textures" / rel.name).resolve())
    for candidate in candidates:
        if candidate.is_file():
            tex = libvcore.ImportedTexture()
            tex.file_path = str(candidate)
            tex.content = content
            # Matches Vernon C++ `ImportedTexture::file(...)` default.
            tex.flip_y = True
            return tex
    return None


def _convert_assimp_material(
    mat_dict: dict, base_dir: Path, index: int, libvcore, assimp_py
):
    """Convert an `assimp_py` material dictionary to `libvcore.ImportedMaterial`
    following the same PBR/Phong mapping as Vernon's original Assimp importer.
    """
    mat = libvcore.ImportedMaterial()
    name = str(mat_dict.get("NAME") or "").strip()
    mat.name = name or f"material_{index}"

    textures: dict[int, list[str]] = mat_dict.get("TEXTURES") or {}

    def first_texture(tex_type: int, content: str):
        paths = textures.get(tex_type)
        if not paths:
            return None
        return _resolve_assimp_texture(
            base_dir, str(paths[0]), content, libvcore
        )

    base_color_raw = mat_dict.get("COLOR_BASE") or mat_dict.get("BASE_COLOR")
    metallic_raw = mat_dict.get("METALLIC_FACTOR")
    roughness_raw = mat_dict.get("ROUGHNESS_FACTOR")
    has_pbr = (
        base_color_raw is not None
        or metallic_raw is not None
        or roughness_raw is not None
    )

    if has_pbr:
        if base_color_raw is not None:
            bc = [float(v) for v in base_color_raw]
            if len(bc) == 3:
                bc.append(1.0)
            mat.base_color = np.asarray(bc[:4], dtype=np.float32)
        mat.metallic = float(metallic_raw) if metallic_raw is not None else 0.9
        mat.roughness = (
            float(roughness_raw) if roughness_raw is not None else 0.2
        )
    else:
        diffuse = [1.0, 1.0, 1.0, 1.0]
        raw_diff = mat_dict.get("COLOR_DIFFUSE")
        if raw_diff is not None and len(raw_diff) >= 3:
            diffuse[0] = float(raw_diff[0])
            diffuse[1] = float(raw_diff[1])
            diffuse[2] = float(raw_diff[2])
        opacity = mat_dict.get("OPACITY")
        # Collada exports sometimes report OPACITY=0.0 for opaque surfaces;
        # only mark translucent for strictly partial opacity in (0, 1).
        if opacity is not None:
            op = float(opacity)
            if 0.0 < op < 1.0:
                diffuse[3] = op
        mat.base_color = np.asarray(diffuse, dtype=np.float32)
        mat.metallic = 0.0
        shininess = float(mat_dict.get("SHININESS", 32.0))
        mat.roughness = _blinn_phong_roughness(shininess)
        mat.blend = "translucent" if diffuse[3] < 1.0 else "opaque"

    raw_emissive = mat_dict.get("COLOR_EMISSIVE")
    if raw_emissive is not None and len(raw_emissive) >= 3:
        mat.emissive = np.asarray(
            [
                float(raw_emissive[0]),
                float(raw_emissive[1]),
                float(raw_emissive[2]),
            ],
            dtype=np.float32,
        )

    base_map = first_texture(assimp_py.TextureType_DIFFUSE, "color")
    if base_map is not None:
        mat.base_color_map = base_map

    normal_map = first_texture(assimp_py.TextureType_NORMALS, "normal")
    if normal_map is None:
        normal_map = first_texture(assimp_py.TextureType_HEIGHT, "normal")
    if normal_map is not None:
        mat.normal_map = normal_map

    emissive_map = first_texture(assimp_py.TextureType_EMISSIVE, "color")
    if emissive_map is not None:
        mat.emissive_map = emissive_map

    occlusion_map = first_texture(assimp_py.TextureType_LIGHTMAP, "linear")
    if occlusion_map is not None:
        mat.occlusion_map = occlusion_map

    return mat


def _build_scene_with_assimp(source: Path, libvcore):
    """Parse any Assimp-supported 3D file directly into `libvcore.ImportedScene`
    via `assimp-py` (zero-copy memoryviews -> numpy -> C++ `CookWriter`)."""
    try:
        import assimp_py
    except ImportError as exc:
        raise AssetImportError(
            f"Importing '{source.suffix}' requires the 'assimp-py' Python "
            "package (`uv sync`)."
        ) from exc

    flags = (
        assimp_py.Process_Triangulate
        | assimp_py.Process_GenNormals
        | assimp_py.Process_JoinIdenticalVertices
        | assimp_py.Process_SortByPType
    )
    try:
        ai_scene = assimp_py.import_file(str(source), flags)
    except Exception as exc:
        raise AssetImportError(
            f"assimp-py failed to import '{source.name}': {exc}"
        ) from exc

    if ai_scene is None or ai_scene.root_node is None:
        raise AssetImportError(
            f"assimp-py returned an empty scene for '{source.name}'."
        )

    base_dir = source.parent.resolve()
    py_materials = [
        _convert_assimp_material(mat_dict, base_dir, idx, libvcore, assimp_py)
        for idx, mat_dict in enumerate(ai_scene.materials)
    ]

    py_meshes: list = []
    ai_mesh_to_py: dict[int, tuple[int, int | None]] = {}
    for ai_idx, ai_mesh in enumerate(ai_scene.meshes):
        if ai_mesh.num_vertices == 0 or ai_mesh.num_faces == 0:
            continue
        indices = np.asarray(ai_mesh.indices, dtype=np.uint32).reshape(-1)
        if indices.size != ai_mesh.num_faces * 3:
            # Skip non-triangle helper meshes (points / lines).
            continue
        points = np.ascontiguousarray(
            np.asarray(ai_mesh.vertices, dtype=np.float32).reshape(-1, 3)
        )
        mesh = libvcore.ImportedMesh()
        mesh.name = str(ai_mesh.name or f"{source.stem}_{ai_idx}")
        mat_idx = (
            int(ai_mesh.material_index)
            if 0 <= int(ai_mesh.material_index) < len(py_materials)
            else None
        )
        slot_name = (
            py_materials[mat_idx].name if mat_idx is not None else "default"
        )
        mesh.slot_names = [slot_name]
        mesh.points = points
        mesh.corner_points = indices.tolist()
        mesh.face_sizes = [3] * int(ai_mesh.num_faces)

        if ai_mesh.normals:
            normals_v = np.asarray(ai_mesh.normals, dtype=np.float32).reshape(
                -1, 3
            )
            if normals_v.shape[0] == points.shape[0]:
                mesh.corner_normals = np.ascontiguousarray(
                    normals_v[indices], dtype=np.float32
                )

        if ai_mesh.texcoords and ai_mesh.texcoords[0]:
            uv_raw = np.asarray(ai_mesh.texcoords[0], dtype=np.float32)
            uv_comp = (
                int(ai_mesh.num_uv_components[0])
                if ai_mesh.num_uv_components
                else int(uv_raw.size // points.shape[0])
            )
            if uv_comp >= 2 and uv_raw.size == points.shape[0] * uv_comp:
                uvs_v = uv_raw.reshape(-1, uv_comp)[:, :2]
                mesh.corner_uvs = np.ascontiguousarray(
                    uvs_v[indices], dtype=np.float32
                )

        if ai_mesh.colors and ai_mesh.colors[0]:
            col_raw = np.asarray(ai_mesh.colors[0], dtype=np.float32)
            if col_raw.size == points.shape[0] * 4:
                cols_v = col_raw.reshape(-1, 4)
                mesh.corner_colors = np.ascontiguousarray(
                    cols_v[indices], dtype=np.float32
                )

        ai_mesh_to_py[ai_idx] = (len(py_meshes), mat_idx)
        py_meshes.append(mesh)

    if not py_meshes:
        raise AssetImportError(f"'{source.name}' contains no triangle meshes.")

    py_nodes: list = []

    def visit(ai_node, parent_idx: int | None) -> None:
        node_idx = len(py_nodes)
        node = libvcore.ImportedNode()
        node.name = str(ai_node.name or f"node_{node_idx}")
        if parent_idx is not None:
            node.parent = parent_idx
        translation, quat_xyzw, scale = _decompose_matrix4(
            ai_node.transformation
        )
        node.translation = translation
        node.rotation = quat_xyzw
        node.scale = scale

        renderers = []
        for ai_mesh_idx in ai_node.mesh_indices:
            mapped = ai_mesh_to_py.get(int(ai_mesh_idx))
            if mapped is None:
                continue
            py_mesh_idx, mat_idx = mapped
            renderer = libvcore.ImportedRenderer()
            renderer.name = py_meshes[py_mesh_idx].name
            renderer.mesh = py_mesh_idx
            if mat_idx is not None:
                renderer.materials = [(0, mat_idx)]
            renderers.append(renderer)
        node.renderers = renderers
        py_nodes.append(node)

        for child in ai_node.children:
            visit(child, node_idx)

    root = ai_scene.root_node
    root_mat = np.asarray(root.transformation, dtype=np.float64)
    root_is_identity = root_mat.shape == (4, 4) and np.allclose(
        root_mat, np.eye(4), atol=1e-6
    )
    if root.mesh_indices or not root_is_identity or not root.children:
        visit(root, None)
    else:
        for child in root.children:
            visit(child, None)

    scene = libvcore.ImportedScene()
    scene.meshes = py_meshes
    scene.materials = py_materials
    scene.nodes = py_nodes
    return scene


def build_imported_scene_from_file(source: Path):
    """Parse a 3D model file directly into a ``libvcore.ImportedScene``.

    Supports ``.stl`` and ``.ply`` with zero-dependency vectorized ``numpy``
    parsers, and 40+ DCC formats (``.fbx``, ``.dae``, ``.3ds``, ``.blend``,
    etc.) via ``assimp-py``. No intermediate ``.glb`` transcoding is performed.
    """
    source = source.resolve()
    if not source.is_file():
        raise AssetImportError(f"Model source does not exist: {source}")

    ext = source.suffix.lower()
    libvcore = _load_libvcore()

    if ext in {".stl", ".ply"}:
        mesh = libvcore.ImportedMesh()
        mesh.name = source.stem
        mesh.slot_names = ["default"]

        if ext == ".stl":
            positions, indices, normals = _read_stl(source)
            mesh.points = positions
            mesh.corner_points = indices.tolist()
            mesh.face_sizes = [3] * (len(indices) // 3)
            mesh.corner_normals = normals
        else:
            positions, indices, normals, colors = _read_ply(source)
            mesh.points = positions
            mesh.corner_points = indices.tolist()
            mesh.face_sizes = [3] * (len(indices) // 3)
            if normals is not None:
                mesh.corner_normals = np.ascontiguousarray(
                    normals[indices], dtype=np.float32
                )
            if colors is not None:
                mesh.corner_colors = np.ascontiguousarray(
                    colors[indices], dtype=np.float32
                )

        renderer = libvcore.ImportedRenderer()
        renderer.name = source.stem
        renderer.mesh = 0

        node = libvcore.ImportedNode()
        node.name = source.stem
        node.renderers = [renderer]

        scene = libvcore.ImportedScene()
        scene.meshes = [mesh]
        scene.nodes = [node]
        return scene

    if ext in MODEL_EXTENSIONS:
        return _build_scene_with_assimp(source, libvcore)

    raise AssetImportError(
        f"'{ext or '<none>'}' is not a supported 3D model format."
    )


def _file_hash64(path: Path) -> int:
    digest = hashlib.blake2b(path.read_bytes(), digest_size=8).digest()
    return int.from_bytes(digest, byteorder="little", signed=False)


def cook_scene(
    scene,
    *,
    output_root: Path,
    asset_id: str,
    material_roots: Sequence[Path],
    content_hash: int = 0,
) -> CookedModelResult:
    """Cook a ``libvcore.ImportedScene`` directly into ``<asset_id>.vprefab``
    + part artifacts through C++ ``CookWriter``."""
    validate_asset_id(asset_id)
    if not material_roots:
        raise AssetImportError(
            "cook_scene requires at least one material_root containing "
            "built-in lit materials."
        )
    out_root = output_root.resolve()
    mat_roots = [str(Path(r).resolve()) for r in material_roots]
    libvcore = _load_libvcore()
    try:
        rel_outputs = libvcore.cook_imported_scene(
            asset_id, scene, str(out_root), mat_roots, int(content_hash)
        )
    except Exception as exc:
        raise AssetImportError(
            f"Cooking model '{asset_id}' failed: {exc}"
        ) from exc

    outputs = tuple((out_root / rel).resolve() for rel in rel_outputs)
    prefab_path = (out_root / f"{asset_id}.vprefab").resolve()
    return CookedModelResult(
        asset_id=asset_id,
        prefab_path=prefab_path,
        outputs=outputs,
    )


def cook_model(
    source: Path,
    *,
    output_root: Path,
    asset_id: str,
    material_roots: Sequence[Path],
) -> CookedModelResult:
    """Parse an authoring 3D file in Python directly into
    ``libvcore.ImportedScene`` and cook ``<asset_id>.vprefab`` + parts via C++
    ``CookWriter``."""
    source = source.resolve()
    scene = build_imported_scene_from_file(source)
    return cook_scene(
        scene,
        output_root=output_root,
        asset_id=asset_id,
        material_roots=material_roots,
        content_hash=_file_hash64(source),
    )


def _gltf_sidecars(source: Path) -> list[tuple[Path, Path]]:
    """Collect relative buffer/image files referenced by a ``.gltf`` file."""
    data = json.loads(source.read_text(encoding="utf-8"))
    base = source.parent.resolve()
    sidecars: list[tuple[Path, Path]] = []
    seen: set[Path] = set()
    for section in ("buffers", "images"):
        for entry in data.get(section, ()):
            uri = entry.get("uri")
            if not isinstance(uri, str) or uri.startswith("data:"):
                continue
            rel = Path(uri)
            if rel.is_absolute() or ".." in rel.parts:
                raise AssetImportError(
                    f"glTF external URI '{uri}' escapes source directory."
                )
            resolved = (base / rel).resolve()
            if not within(resolved, base) or not resolved.is_file():
                raise AssetImportError(
                    f"glTF external resource '{uri}' not found beside "
                    f"{source.name}."
                )
            if rel not in seen:
                seen.add(rel)
                sidecars.append((resolved, rel))
    return sidecars


def _mtl_texture_path(tokens: Sequence[str]) -> str | None:
    """Extract texture path from an MTL ``map_*`` directive."""
    idx = 1
    while idx < len(tokens) and tokens[idx].startswith("-"):
        flag = tokens[idx]
        idx += 1
        if flag in {"-o", "-s", "-t"}:
            idx += 3
        elif flag in {"-mm"}:
            idx += 2
        elif flag in {
            "-bm",
            "-boost",
            "-texres",
            "-clamp",
            "-blendu",
            "-blendv",
            "-imfchan",
            "-type",
        }:
            idx += 1
    if idx >= len(tokens):
        return None
    return " ".join(tokens[idx:])


def _obj_sidecars(source: Path) -> list[tuple[Path, Path]]:
    """Collect ``.mtl`` libraries and texture maps referenced by an ``.obj``."""
    base = source.parent.resolve()
    sidecars: list[tuple[Path, Path]] = []
    seen: set[Path] = set()
    mtl_files: list[Path] = []
    obj_text = source.read_text(encoding="utf-8", errors="replace")
    for raw_line in obj_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(maxsplit=1)
        if len(parts) == 2 and parts[0].lower() == "mtllib":
            rel = Path(parts[1].strip())
            if rel.is_absolute() or ".." in rel.parts:
                continue
            resolved = (base / rel).resolve()
            if (
                within(resolved, base)
                and resolved.is_file()
                and rel not in seen
            ):
                seen.add(rel)
                sidecars.append((resolved, rel))
                mtl_files.append(resolved)

    for mtl in mtl_files:
        mtl_dir = mtl.parent.resolve()
        mtl_text = mtl.read_text(encoding="utf-8", errors="replace")
        for raw_line in mtl_text.splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            tokens = line.split()
            if not tokens or not tokens[0].lower().startswith(
                ("map_", "bump", "disp", "decal", "norm")
            ):
                continue
            tex_str = _mtl_texture_path(tokens)
            if not tex_str:
                continue
            tex_path = (mtl_dir / tex_str.replace("\\", "/")).resolve()
            if not within(tex_path, base) or not tex_path.is_file():
                continue
            rel = tex_path.relative_to(base)
            if rel not in seen:
                seen.add(rel)
                sidecars.append((tex_path, rel))
    return sidecars


def import_model(
    request: ModelImport,
    asset_root: Path,
    destination: Path = Path(),
    force: bool = False,
    validate: bool = True,
) -> Path:
    """Import a native 3D model (``.gltf``, ``.glb``, ``.obj``) into an
    authored asset root (``<stem>.model.json`` + source + sidecars) and
    validate it through C++ ``VernonModel``.

    Authoring formats (``.fbx``, ``.dae``, ``.stl``, ``.ply``, ``.3ds``, etc.)
    should be cooked directly into ``.vprefab`` via ``cook_model`` /
    ``cook_scene`` instead of transcoded through intermediate ``.glb`` files.
    """
    source = request.source.resolve()
    if not source.is_file():
        raise AssetImportError(f"Model source does not exist: {source}")

    ext = source.suffix.lower()
    if ext in AUTHORING_MODEL_EXTENSIONS:
        raise AssetImportError(
            f"'{ext}' is not a native C++ runtime format. Cook it directly "
            "into `.vprefab` via `python -m engine.assets cook-model` "
            "(or `engine.assets.models.cook_scene` for custom Python "
            "importers)."
        )
    if ext not in NATIVE_MODEL_EXTENSIONS:
        raise AssetImportError(
            f"Unsupported model extension: {ext or '<none>'}"
        )

    asset_root = asset_root.resolve()
    directory = destination_directory(asset_root, destination)
    stem = source.stem
    inferred_rel = (directory / stem).relative_to(asset_root).as_posix()
    authored_id = (
        request.asset_id if request.asset_id is not None else inferred_rel
    )
    validate_asset_id(authored_id)

    authored_source_name = source.name
    files_to_write: list[tuple[Path, bytes]] = [
        (directory / authored_source_name, source.read_bytes())
    ]
    sidecars = (
        _gltf_sidecars(source)
        if ext == ".gltf"
        else _obj_sidecars(source)
        if ext == ".obj"
        else []
    )
    for src_path, rel_path in sidecars:
        files_to_write.append((directory / rel_path, src_path.read_bytes()))

    manifest_path = directory / f"{stem}{MODEL_MANIFEST_SUFFIX}"
    manifest = {
        "schema_version": MODEL_MANIFEST_VERSION,
        "type": "model",
        "id": authored_id,
        "source": authored_source_name,
    }
    files_to_write.append((manifest_path, json_bytes(manifest)))

    with AuthoredWrites(force) as writes:
        for path, content in files_to_write:
            writes.write(path, content)
        if validate:
            try:
                _load_libvcore().validate_model_asset(str(manifest_path))
            except Exception as exc:
                raise AssetImportError(
                    f"Model validation failed for '{source.name}': {exc}"
                ) from exc

    return manifest_path
