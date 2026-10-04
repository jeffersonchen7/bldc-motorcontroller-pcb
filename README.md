# BLDC Motor Controller PCB

Custom PCB for a brushless DC (BLDC) motor controller.

## Design target

The power stage is being developed to support bus voltages up to **70 V**. This
is a design goal, not yet a validated operating rating.

## Revision status

### V3.1 — demonstrated result

V3.1 successfully ran at **44 V** and **60% duty cycle**. This result applies
to V3.1 specifically and should not be interpreted as a validation result for
later revisions or for the 70 V design target.

### V3.5 — power-side improvements

V3.5 tightens and improves the power-side architecture, including:

- Tighter gate-drive loops.
- Three shunt resistors, replacing the two-shunt arrangement in prior versions.
- A fix for the earlier SPA/SNA issue.

These changes are intended to improve the power stage and current sensing as
the design progresses toward the 70 V target.
