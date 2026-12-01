# Log

Newest first. One entry per commit on `main`; "no commit" marks work outside the repository or not yet committed.

- Dec 1st, 2026 (commit: 6e869ed, "Populate docs: diagrams, format guides, bibliographies and shared documents"):
    - `docs/` populated to match the traversability repository's `docs/`, for the EECE5550 side:
        - `docs/diagrams/`: the Go2 diagrams (high level, low level, one per component, `diagram_description.md`, PNG/PDF `exports/` with `all_diagrams.pdf`, `old/`), copied from traversability `docs/diagrams/` (the same as the EECE555x_Project_Diagrams repository); `eece5550/` adds the EECE5550 proposal dataflow diagrams.
        - `docs/references/tex/eece5550/` and `master/`: bibliographies with a `.tex` each, copied from traversability `references/tex/`; `docs/references/pdfs/RohitThesis.pdf` from traversability `references/pdf/`.
        - `docs/researchpapers.md` and `docs/Useful Information.md`, copied from traversability `docs/`.
        - `docs/coding-standards/`: the format guides, plain copies of github.com/ArcKnight01/coding-standards at 1a64a60 (the maintained version); refresh by copying the files over.
        - `docs/notes/`: empty for now.
    - `README.md`: centered header, packages, file structure, key files, references and licence, following `docs/coding-standards/readme-format.md`.

- Dec 1st, 2026 (commit: 39d9b09, "Added a swing leg controller package", Matt Geisel):
    - `swing-leg-controller/`: `ament_cmake` package skeleton.

- Nov 10th, 2026 (commits: 9dfc359, 411b1e4, 0219a6a, Aidan Carrier):
    - Initial commit: `README.md`, `LICENSE` (MIT), `.gitignore`; project description and contributors.
