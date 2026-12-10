# Third-party dependency notices

**Goal:** Identify the direct third-party dependencies referenced by this source-only export. Their packages are obtained separately; this file does not grant a project license, asset redistribution rights, or clearance for a binary bundle.

Python versions below are declared in `neck-follow/candidate/pyproject.toml` and resolved in `neck-follow/candidate/uv.lock`. The license information is the stated metadata in locally installed matching distributions, not a substitute for the full license and notice texts accompanying the exact distribution.

| Dependency | Version | License information in installed metadata |
| --- | --- | --- |
| NumPy | 2.5.3 | BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0 |
| SciPy | 1.18.1 | No SPDX expression in metadata; installed distribution includes `LICENSE.txt` and bundled-library notices. |
| MuJoCo | 3.14.0 | Apache-2.0; installed distribution also includes `LICENSES_THIRD_PARTY.md`. |
| Pinocchio (`pin`) | 4.1.0 | BSD-3-Clause |
| LiveKit (`livekit`) | 1.1.20 | Apache-2.0; local RTC resources include WebRTC notices. |
| LiveKit API (`livekit-api`) | 1.2.1 | Apache-2.0 |
| Pillow | 12.3.0 | MIT-CMU |
| protobuf | 6.33.6 | Metadata says 3-Clause BSD License. |
| Ruckig | 0.19.4 | Metadata says MIT License. |
| websockets | 17.2 | BSD-3-Clause |
| pytest (test extra) | 9.1.1 | MIT |
| PyAV (`av`, AVC extra) | 18.1.0 | BSD-3-Clause |

`neck-follow/candidate/operator/preview/package-lock.json` declares Three.js 0.186.1 (MIT), and Playwright and Playwright Core 1.64.1 (Apache-2.0, development dependencies). The actual Three.js package includes its copyright and license text; Playwright packages include their own notices. Chromium is obtained separately.

The older Feather handoff viewer includes its archived Three.js modules and [MIT license](feather-edge/handoff/viewer/vendor/LICENSE). The Feather Edge Unity package manifest points to separately acquired Unity and LiveKit packages. The private geometry and controller asset bundle remains external.

The lockfiles also contain transitive and platform-dependent components; consult the exact installed distributions for their license and notice files. For example, the local Qhull distribution contains its own `COPYING.txt`; NumPy, SciPy, MuJoCo and LiveKit distributions include additional bundled-component notices. A wheel, native executable, browser, server or other bundle requires an inventory and notices for its actual bytes, including bundled libraries and their terms. The source export does not include the installed environments or generated binaries under its ordinary candidate boundary.

Python, uv, Node.js, a compiler, FFmpeg, EGL, systemd and LiveKit server are independently acquired tools or system components and are not licensed by this project. The separately obtained model meshes, URDF, scene and collision profile have unresolved provenance and redistribution rights; the asset hashes establish identity only.
