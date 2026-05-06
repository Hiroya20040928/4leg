# LaTeX/PDF build check

Generated on 2026-05-01 JST.

## Outputs

- `hardware_remaining.tex`
- `hardware_remaining.pdf`
- `simulation_complete.tex`
- `simulation_complete.pdf`

## Build command

```bash
cd /home/hiroya0928/unitree_a1_lab/conditional_lateralization_a1/thesis/latex
/home/hiroya0928/.local/bin/tectonic --keep-logs hardware_remaining.tex
/home/hiroya0928/.local/bin/tectonic --keep-logs simulation_complete.tex
```

## Verification

- `hardware_remaining.pdf`: 28 pages, text extraction succeeded, conclusion and reproduction sections present.
- `simulation_complete.pdf`: 25 pages, text extraction succeeded, conclusion and reproduction sections present.
- Representative pages were rendered with PyMuPDF and visually checked for blank-page or gross layout failure.
- Remaining TeX warnings are font-path reproducibility warnings and underfull line-break warnings; no fatal error remained.

## Scope note

`hardware_remaining.pdf` is the pre-hardware thesis version. It keeps real A1 hardware testing as the remaining validation.
`simulation_complete.pdf` is the simulation-only thesis version. It concludes only within the stated simulation assumptions and does not claim hardware performance.
