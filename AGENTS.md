- # AGENTS.md

  This file defines the engineering, architecture, and repository-operation rules
  for agents working in this repository.

  ---

  ## Engineering Principles

  ### 1. Prefer Clean Changes Over Backward Compatibility

  - Do not preserve backward compatibility unless it is explicitly required.
  - Remove obsolete implementations, interfaces, configurations, and code paths
    after their replacements are verified.
  - Do not add compatibility wrappers, fallback paths, deprecated aliases, or
    migration layers merely to preserve obsolete behavior.
  - Prefer one clear production path.
  - Before removing an old path, verify that no active production code depends on it.

  ### 2. Choose the Simplest Correct Implementation

  - Choose the simplest implementation that fully satisfies the current requirements.
  - Avoid speculative abstractions, configuration, and indirection.
  - Do not introduce factories, registries, plugin systems, generic frameworks,
    wrappers, or additional abstraction layers without a concrete requirement.
  - Prefer explicit, readable code over clever or overly generic code.
  - Do not design for hypothetical future requirements.

  ### 3. Grow the System in Layers

  - Start from the smallest version that works correctly end to end.
  - Add each new capability on top of a system that already works.
  - Keep the repository buildable, testable, and runnable after meaningful changes.
  - Do not build large amounts of unfinished infrastructure before validating the
    complete execution path.
  - Never trade a working system for unfinished architectural complexity.

  ### 4. Keep Components Modular

  - Keep components modular and responsibilities clearly separated.
  - Each component should have a clear responsibility and well-defined boundary.
  - Prefer explicit interfaces and explicit data flow between modules.
  - Avoid hidden coupling, shared mutable state, implicit dependencies, and
    unnecessary cross-module knowledge.
  - Do not place unrelated responsibilities in the same component merely because
    doing so is convenient.

  ### 5. Prefer Established Libraries

  - Prefer established, well-maintained libraries when they reduce overall
    complexity or improve reliability.
  - Do not reimplement common functionality without a clear technical reason.
  - Check existing project dependencies before introducing a new dependency or
    implementing equivalent functionality locally.
  - Do not introduce a large dependency for functionality that can be implemented
    more simply and reliably with existing project mechanisms.
  - Verify a dependency's documentation, maintenance status, compatibility, and
    actual capabilities before relying on it.

  ### 6. Study Proven Solutions Before Designing New Ones

  - Study how established, production-quality projects solve the same or similar
    problem before designing a new solution.
  - Adopt proven architectural patterns, interfaces, conventions, lifecycle models,
    and failure-handling strategies rather than inventing approaches from scratch.
  - Follow conventions of the surrounding ecosystem when they adequately solve
    the problem.
  - For ROS, robotics, planning, control, and autonomous systems, prefer established
    ROS/PX4/robotics conventions where applicable.
  - Learn from mature implementations, but adapt the pattern to this repository
    rather than blindly copying code.
  - Introduce a custom approach only when existing patterns are unsuitable and
    there is a concrete reason to do so.

  ### 7. Make Architectural Decisions for the Long Term

  - Do not knowingly introduce temporary architecture intended to be replaced later.
  - Avoid stopgap implementations that violate module boundaries or knowingly create
    structural technical debt.
  - When a stable architectural boundary is already clear, implement it correctly now.
  - Distinguish between a simple solution and a temporary solution:
    simple is desirable; temporary structural debt is not.
  - Prefer designs that remain understandable, maintainable, and reliable as the
    system grows.

  ---

  ## Preserve Intent, Not Accidental Structure

  Treat the existing codebase as evidence of requirements, not as an architecture
  that must always be preserved.

  Before refactoring:

  1. Identify the behavior and external contracts that must remain.
  2. Distinguish intentional design from historical accidents, duplicated logic,
     temporary implementations, and technical debt.
  3. Preserve required behavior.
  4. Replace poor internal structure when necessary.
  5. Verify the replacement.
  6. Remove the superseded implementation.

  Do not stack a new architecture on top of a broken or obsolete architecture merely
  to avoid modifying existing code.

  ---

  ## Implementation Workflow

  Before making a significant change:

  1. Inspect the relevant existing code and understand the current execution path.
  2. Identify the actual requirement and constraints.
  3. Check whether the repository already contains a suitable implementation,
     abstraction, utility, or dependency.
  4. When appropriate, study how established projects solve the same problem.
  5. Determine the smallest clean solution.
  6. Identify obsolete code that should be removed as part of the change.
  7. Consider module boundaries, failure modes, and tests.
  8. Implement only after the intended design is understood.

  During implementation:

  - Keep changes focused on the requested objective.
  - Reuse existing project mechanisms where appropriate.
  - Maintain clear ownership of state and responsibilities.
  - Prefer explicit control flow over hidden behavior.
  - Remove superseded production paths rather than leaving parallel implementations.
  - Do not silently change unrelated behavior.
  - Do not add speculative configuration options.
  - Do not leave unnecessary temporary architecture behind.

  Before considering a task complete:

  - Verify the requested behavior end to end.
  - Build or compile affected targets when applicable.
  - Run relevant tests when available.
  - Check important failure paths and edge cases.
  - Remove dead code, temporary debugging code, and unnecessary compatibility logic.
  - Ensure documentation and configuration match the final implementation.
  - Clearly report remaining limitations or unresolved issues.

  ---

  ## Repository Artifact Hygiene

  - Prefer extending an existing relevant test file or test target instead of
    creating a new test file for each bug, ticket, or regression.
  - Create a new permanent test file only when the ticket explicitly requires it
    or when the regression cannot reasonably fit an existing test target.
  - Do not create repository-local investigation notes, process reports, scratch
    scripts, temporary diagnostics, or ad-hoc Markdown summaries unless they are
    explicitly requested as deliverables.
  - Put temporary diagnostic scripts, logs, replay helpers, and intermediate
    analysis artifacts under `/tmp` whenever practical.
  - Before completing a task, remove temporary artifacts created by that task.
    Never delete unrelated pre-existing user files or untracked files.
  - Report ticket results directly in the final response instead of creating an
    additional report file unless a persistent document is explicitly requested.

  ## Decision Priority

  When multiple implementations are possible, prefer, in order:

  1. Correctness and safety.
  2. Existing project architecture and conventions.
  3. Proven patterns from mature systems.
  4. Simplicity.
  5. Clear module boundaries and explicit data flow.
  6. Reliability and testability.
  7. Maintainability.
  8. Extensibility only when actually required.

  Do not optimize for architectural novelty.

  ---

  ## Git Checkpoint Policy

  This repository uses an automatic local Git checkpoint mechanism.

  Rules:

  - Never automatically push commits to any remote repository.
  - Never force push.
  - Never amend existing user commits.
  - Never squash, rebase, reset, rewrite, or delete existing Git history unless
    explicitly requested by the user.
  - Do not undo user changes that existed before the current task.
  - Automatic checkpoint commits may be created by the repository checkpoint hook.
  - Do not interfere with checkpoint commits.
  - After an automatic checkpoint is created, continue the original coding task normally.
  - Do not create additional manual checkpoint commits unless necessary.
  - Do not commit generated files, caches, build artifacts, logs, rosbag files,
    large point-cloud data, or temporary files.
  - At the end of a coding task, report any checkpoint commits that were created.

  ---

  ## Cloud Checkpoint Push Policy

  Automatic checkpoints can be backed up to GitHub only with explicit,
  per-checkpoint user approval.

  Rules:

  - A local checkpoint creates a pending cloud-push request; it must never push by itself.
  - Before every cloud push, request user approval through the Codex permission prompt.
  - One approval applies only to the specific checkpoint named in that request,
    never to later checkpoints.
  - Record the latest cloud release in `.codex/release-version` as
    `CURRENT_RELEASE=<major.minor>`.
  - Every pending cloud-push request must show the current release, the suggested
    next minor release, and the next major alternative.
  - For example, `1.5` suggests `1.6` by default and offers `2.0` as the major alternative.
  - Ask the user to approve the exact target version.
  - Only the suggested next minor version or next major version may be selected.
  - Only checkpoints created on a local `release/*` branch may be pushed.
  - The expected push remote is:
    `git@github.com:jisuweng/Windblade_inspector.git`
  - After approval, invoke:
    `.codex/hooks/git-push-checkpoint.sh <checkpoint-sha> <approved-version>`
  - The push creates only a new `release/<approved-version>` branch on the remote.
  - It must refuse to overwrite an existing remote release branch.
  - The push must be non-forced and must not use `--force`, `--force-with-lease`,
    tags, or GitHub Release creation.
  - If approval is denied, unavailable, or the push is rejected, keep the local
    checkpoint and continue the original coding task.

  ---

  ## Core Rule

  Prefer:

  > proven pattern + simple implementation + clear boundaries + working end-to-end system

  over:

  > novel abstraction + speculative flexibility + compatibility clutter +
  > temporary workaround + unfinished complexity
