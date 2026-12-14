# Stereo mode (fork)

This is a maintained fork of [vkd3d-proton](https://github.com/HansKristian-Work/vkd3d-proton), used by
DisplayXR Play. It adds an opt-in stereo mode to the D3D12 path, a side-by-side pass for games that
draw both eyes themselves, and a repair for one shader fault in Unreal Engine 4 instanced stereo.
With these off, rendering is upstream's.

Please report faults seen with this fork here, not to the vkd3d-proton project.

- Base: upstream commit `ef9a02e8`. All of our changes are the commits on top of it.
- Enable: `VKD3D_STEREO=1`, in the environment or in a `vkd3d.conf` next to the game's executable.
- Submodule `subprojects/dxil-spirv`: a companion fork that adds a per-eye position shift.
- Build: as upstream (see the top-level README), after `git submodule update --init --recursive`.
  `.github/workflows/artifacts.yml` is the build that produces the released DLLs.
- License: LGPL-2.1, as upstream (`LICENSE`, `COPYING`). Files carrying an SPDX line keep the
  license named there.
