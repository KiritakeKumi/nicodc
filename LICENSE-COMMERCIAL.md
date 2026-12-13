# Commercial Licensing for `nicodc`

Copyright (c) 2026 Kiritake Kumi. All rights reserved.

`nicodc` is **dual-licensed** to support unrestricted open-source collaboration while reserving proprietary commercial rights for the copyright holder.

## 1. Open-Source License (Free & Unrestricted for Open-Source Projects)

All hardware designs, SystemVerilog RTL (`rtl/`), FPGA example projects (`syn/ms1768_dc/`), specifications (`spec/`), verification suites (`sim/`), reference pixel models (`model/`), and generator tools (`tools/`) are licensed under the **CERN Open Hardware Licence Version 2 – Strongly Reciprocal (`CERN-OHL-S-2.0`)** (see [`LICENSE`](LICENSE) and [`LICENSES/CERN-OHL-S-2.0.txt`](LICENSES/CERN-OHL-S-2.0.txt)).

Under `CERN-OHL-S-2.0`, you may freely use, study, modify, simulate, synthesize, manufacture, and distribute `nicodc`—including for academic, hobbyist, or open-source commercial projects—**provided that you comply with all reciprocal disclosure obligations of CERN-OHL-S v2** (in particular, publishing the complete source of your modified or integrated hardware design under `CERN-OHL-S-2.0`).

The Linux DRM/KMS kernel driver in `sw/nicodc/` is separately licensed under `GPL-2.0-only` (with shared register/helper headers and userspace utilities dual-licensed under `GPL-2.0-only OR MIT`), as indicated by the SPDX headers in each source file.

## 2. Commercial License (Proprietary / Closed-Source Use)

If you wish to use, integrate, modify, tape out, synthesize, or distribute `nicodc` (in whole or in part) **without** complying with the strongly reciprocal open-source obligations of `CERN-OHL-S-2.0`—for example:

- Integrating `nicodc` into a **closed-source ASIC, SoC, or chiplet**;
- Shipping `nicodc` inside a **proprietary FPGA bitstream or commercial hardware product** without releasing the enclosing hardware source under `CERN-OHL-S-2.0`;
- Making **private modifications** to the RTL, verification environment, or specifications that you do not intend to publish under `CERN-OHL-S-2.0`; or
- Requiring custom IP customization, integration engineering support, warranty, or indemnification;

you **must** obtain a separate written **Commercial License** from the copyright holder prior to such use or distribution.

## 3. Contact for Commercial Licensing

To request a commercial license, evaluation agreement, or custom engineering support, please contact:

- **Copyright Holder:** Kiritake Kumi
- **Email:** root@niconiconi.us
- **Repository:** https://github.com/KiritakeKumi/nicodc

Please include a brief description of your target product (FPGA / ASIC / SoC), intended configuration (`FULL` vs. `MPW_BASIC` or custom), and deployment scope.
