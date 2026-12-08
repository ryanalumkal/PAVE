# RM_IHPSG13_1P_1024x16_c2_bm_bist

IHP SG13G2 foundry-provided 1024 x 16 single-port SRAM macro with BIST, used
as the shared 2 KB data memory (`dmem` in `src/project.v`): one byte per
access, written through the bit mask and read by its lane.

- Repository: https://github.com/IHP-GmbH/IHP-Open-PDK
- Commit: `87d87d893bf6e0d61432e4ef22de8f9d616b31b0`
- Path: `ihp-sg13g2/libs.ref/sg13g2_sram/` (gds, lef, lib, cdl; the Verilog
  models are in `test/models/`)

These files are part of IHP-Open-PDK and are licensed under the Apache License 2.0.
