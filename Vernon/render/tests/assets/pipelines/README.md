# Cooked pipeline test assets

`opengl_triangle`, `cuda_scale`, and `cpu_scale` are complete outputs from the
external VernonDSL cooker. Do not reconstruct their manifests in CMake or edit
their artifacts by hand.

From the Vernon repository, regenerate them with a distributed
`vernon-cook-shader` and `vernon-compile`:

```powershell
$source = "$env:VERNON_DSL_SOURCE/python/tests/pipeline_asset_fixture.py"
$root = "Vernon/render/tests/assets/pipelines"

vernon-cook-shader "${source}:triangle_asset" --asset-root (Split-Path $source) `
  --compiler $env:VERNON_COMPILER --target opengl -o "$root/opengl_triangle"
vernon-cook-shader "${source}:scale_asset" --asset-root (Split-Path $source) `
  --compiler $env:VERNON_COMPILER --target cuda -o "$root/cuda_scale"
vernon-cook-shader "${source}:scale_asset" --asset-root (Split-Path $source) `
  --compiler $env:VERNON_COMPILER --target cpu -o "$root/cpu_scale"
```

The checked-in CPU fixture is Windows x86-64 native code. Other platforms skip
that fixture until a matching cooker output is added.
