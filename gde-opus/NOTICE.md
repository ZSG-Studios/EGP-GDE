# Third-party notices

## Opus (libopus)

- Upstream: https://github.com/xiph/opus
- Commit: `20d68ddd27e124a046f77b27c9cc7b97e9605044` (2026-11-30, "Switch to CELT right away when redundancy cannot fit")
- License: BSD-3-Clause. [COPYING](licenses/opus-COPYING.txt) preserves the full license and copyright text from the pinned checkout.
- Patent licenses (royalty-free, listed in `opus/COPYING`):
  - Xiph.Org Foundation: https://datatracker.ietf.org/ipr/1524/
  - Microsoft Corporation: https://datatracker.ietf.org/ipr/1914/
  - Broadcom Corporation: https://datatracker.ietf.org/ipr/1526/
- [LICENSE_PLEASE_READ.txt](licenses/opus-LICENSE_PLEASE_READ.txt) preserves the upstream contributor terms and the additional Skype Limited IETF disclosure.
- Local modifications: none. Vendored unmodified in `opus/` and built statically via CMake (`OPUS_DRED=OFF`, `OPUS_OSCE=OFF`, `OPUS_DEEP_PLC=OFF`, `OPUS_ENABLE_FLOAT_API=ON`, `OPUS_STATIC_RUNTIME=ON` on MSVC).
