# Cooked Program test assets

`opengl_triangle`, `cuda_scale`, and `cpu_scale` are complete outputs from the
external VernonDSL cooker. Do not reconstruct their manifests in CMake or edit
their artifacts by hand.

From the Vernon repository, regenerate them with a distributed
the VernonDSL checkout:

```powershell
$dsl = $env:VERNON_DSL_SOURCE
$source = "$dsl/python/tests/program_asset_fixture.py"
$root = "Vernon/render/tests/assets/pipelines"

uv run --project $dsl --frozen vernon-cook-program `
  "${source}:triangle_asset" --target opengl -o "$root/opengl_triangle"
uv run --project $dsl --frozen vernon-cook-program `
  "${source}:scale_asset" --target cuda -o "$root/cuda_scale"
uv run --project $dsl --frozen vernon-cook-program `
  "${source}:scale_asset" --target cpu -o "$root/cpu_scale"
```

The checked-in CPU fixture is Windows x86-64 native code. Other platforms skip
that fixture until a matching cooker output is added.
