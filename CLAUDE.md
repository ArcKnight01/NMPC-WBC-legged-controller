@AGENTS.md

# Instructions
**commit all files before and after making any code changes**

## Reference folders (read before starting)
- `docs/coding-standards/` first, the most important: `engineering-workflow.md`, `code_format.md`, `companion-doc-format.md`, `readme-format.md`. Follow them for every change.
- `docs/references/`: papers (`pdfs/`, e.g. grandia2023perceptive) and the Go2 equation reference and algorithms companion PDFs.
- Each package's living handoff and audit: `<package>/docs/<package>.handoff.md` (work left, owner decisions, runs needed) and `<package>.audit.md` (open review findings); traversability's `docs/handoffs/README.md` and `docs/audits/AUDIT.md` index them. Check a claim (done, stub, wired) against the code before relying on it.
- `docs/changelog/changelog.md`: what changed, by commit.

## AI notes: first-principles, modular building-block design
Read `code_format.md` §7 ("Rules for AI agents") and `engineering-workflow.md` §11 and §13 before writing code.
- Every part of the code must be understandable from first principles. It is built from small building blocks whose bodies read like the equations and pseudocode they implement.
- Two kinds of function:
  - A **mathematical building block** does exactly one calculation, matching its pseudocode.
  - A **higher-level function** is made of calls to building blocks.
  - A multi-step calculation is split into building blocks, never written inside one.
- Directness first: match the pseudocode, and defer robustness and efficiency to separate, approved passes (note the robust alternative in a comment).
- Building blocks never touch ROS. Nodes convert messages and call the blocks. Every block gets a unit test with no ROS running.
- **Bidirectional traceability:** one stable algorithm ID links the diagram block, the equation reference, the companion-doc pseudocode, the code stub, the implementation and the test.
  - Forward: an equation leads to the function that implements it.
  - Backward: the code's `Reference:` and `Companion:` comments lead back to the equation and the pseudocode.
  - Keep both directions working when anything is added, renamed or moved.
- Keep my variable names exactly as written. Use the naming prefixes for new names only. Don't add helper functions unless asked. Don't reference `code_format.md` inside the code.
- Explain things from first principles, in a professional, academic tone.
- a console is in place in `EECE555x_Project_Diagrams/console/` please update it when changes are made so traceability is preserved
- when discovering ISSUES, flag it for review by adding an issue in the ISSUES.md issue tracker, a helper script (`EECE555x_Project_Diagrams/console/issue_tracker.py`, used by the console's Flag for review form) allows you to add to that without editing it directly.

## Writing code
- Write the code without stopping between passes, but always in five passes (engineering-workflow.md §8):
  1. equations in the companion doc (when making new equations, extracting from user given sources, or Markdown files, or LaTeX, please add them to EECE555x_Project_Diagrams' equation_reference, this is where you can source equations from and check them against, follow companion-doc-format.md)
  2. pseudocode in function stubs whose names follow code_format.md, and are direct math translation of equations to pseudocode
  3. check the pseudocode against the equations (should be a straightforward match) with math formulas)
  4. code implementation  
  5. check the code against the pseudocode (following code_format.md, should be direct straightforward implementations of math and pseudocode)
- Report which passes ran and what each check found.
- Open questions in the math go to me. Meanwhile take the most conservative option and say so.
- Never change approved math, rename my variables or add abstractions.
- Fixes to estimation use on-robot data only. Ground truth is for evaluation.
- add changes to changelog at the end of completing the prompted objective

## Commits
- Every commit gets an entry in `docs/changelog/changelog.md` with its hash (in both repos).
- GitHub over SSH.
- Push after every commit, each commit on its own (the change and its changelog commit are pushed separately, never batched); push to feat/robust-testing and devel.

## Builds and simulation
- Build in a memory-capped scope: `systemd-run --user --scope -p MemoryMax=5G colcon build ... --parallel-workers 2`.
- One sim at a time. Check that none of mine is running before starting one.

## Launch files and README
- Launch scripts are for me: one command starts everything, and the calling terminal is the keyboard.
- README wording:
  - "our MPC-WBC controller implementation"
  - "Legubiao quadruped_ros2_control baseline"
  - "Legubiao quadruped_ros2_control with our swing leg controller"
  - "controller options"
  - "exact ground truth height", "odometry position"
  - Never "stock", "custom stack".

## Issue register

- Update the repository-root ISSUES.md when a handoff, audit, or implementation
  pass discovers, changes, or resolves an issue in this repository.
- Keep a stable issue ID. Use headings in the form “### [Open] ID · Title”,
  with Open, Decision, Blocked, or Resolved as the status. Record the evidence,
  next action or owner choice, and verification needed for closure. Link the
  relevant handoff or source. Check the current revision before carrying a
  finding forward.

Use `KaTeX` when writing equations. Use `mermaid` when writing simple diagrams in chat, with L to R flow and right angle elbow connectors.

Please ask in a dialog with what you plan on adding or changing when you'd like to modify this or AGENTS.md
