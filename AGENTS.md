## Git Checkpoint Policy

This repository uses an automatic local Git checkpoint mechanism.

Rules:

- Never automatically push commits to any remote repository.
- Never force push.
- Never amend existing user commits.
- Never squash, rebase, reset, rewrite, or delete existing Git history unless explicitly requested by the user.
- Do not undo user changes that existed before the current task.
- Automatic checkpoint commits may be created by the repository checkpoint hook.
- Do not interfere with checkpoint commits.
- After an automatic checkpoint is created, continue the original coding task normally.
- Do not create additional manual checkpoint commits unless necessary.
- Do not commit generated files, caches, build artifacts, logs, rosbag files, large point-cloud data, or temporary files.
- At the end of a coding task, report any checkpoint commits that were created.

## Cloud Checkpoint Push Policy

Automatic checkpoints can be backed up to GitHub only with explicit, per-checkpoint
user approval.

Rules:

- A local checkpoint creates a pending cloud-push request; it must never push by itself.
- Before every cloud push, request user approval through the Codex permission prompt.
- One approval applies only to the specific checkpoint named in that request, never to later checkpoints.
- Record the latest cloud release in `.codex/release-version` as `CURRENT_RELEASE=<major.minor>`.
- Every pending cloud-push request must show the current release, the suggested next minor release, and the next major alternative. For example, `1.5` suggests `1.6` by default and offers `2.0` as the major alternative.
- Ask the user to approve the exact target version. Only the suggested next minor version or next major version may be selected.
- Only checkpoints created on a local `release/*` branch may be pushed.
- The expected push remote is `git@github.com:jisuweng/Windblade_inspector.git`.
- After approval, invoke `.codex/hooks/git-push-checkpoint.sh <checkpoint-sha> <approved-version>`.
- The push creates only a new `release/<approved-version>` branch on the remote; it must refuse to overwrite an existing remote release branch.
- The push must be non-forced and must not use `--force`, `--force-with-lease`, tags, or GitHub Release creation.
- If approval is denied, unavailable, or the push is rejected, keep the local checkpoint and continue the original coding task.
