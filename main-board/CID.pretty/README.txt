CID project-local footprint library (CID.pretty)

Registered in ../fp-lib-table as nickname "CID" via ${KIPRJMOD}/CID.pretty. KiCad reads only the
*.kicad_mod files; the STEP files are their 3D models, each named for the vendor part it came from.

Footprints are named for their package (KiCad naming), never for a part number, so a fab can match
an in-stock part in the same package. The library holds only what the board uses:

  LGA-16_3x3mm_P0.5mm                                   U1, U2 (MMC5983MA)       model MMC5983MA.stp
  ST_LGA-14L_2.5x3mm_P0.5mm                             U3 (ASM330LHHXTR)        model ASM330LHHXTR.step
  VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_ThermalVias    U10 (BQ24075RGTR)        model BQ24075RGTR.stp
  SOT-23                                                Q1 (DMP2045U-7)          model DMG2305UX.stp (same SOT-23 body)
  Buzzer_SMD_9x9mm_P8.7mm                               BZ1 (CPT-9019A-SMT-TR)   model CPT-9019A-SMT-TR.stp
