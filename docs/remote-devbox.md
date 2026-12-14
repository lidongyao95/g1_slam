# Remote devbox

Development machine for builds, unit tests and simulation. This file describes it in
abstract terms only; real addresses and access details are kept on the bastion, not here.

## Topology

```
local machine ──ssh──> bastion ──(private link)──> devbox
```

- The local machine holds one key, which on the bastion can only call `run`.
- The bastion owns the link to devbox and all real connection settings.
- devbox has no inbound access from anywhere else and no route back to the local machine.

## Interface

| Verb | Use | Does |
|---|---|---|
| `exec` | `printf '%s' "$cmd" \| ssh bastion 'run exec'` | runs the script from stdin on devbox |
| `push` | `tar cz -C <dir> . \| ssh bastion 'run push <dest>'` | unpacks the tar into `<dest>` (`-n` = dry run) |
| `pull` | `ssh bastion 'run pull <path>' \| tar xz` | streams `<path>` back as a tar |
| `status` | `ssh bastion 'run status'` | reachability and load |

Relative paths are relative to `$DEVBOX_BASE`. Scripts run by `exec` see `$DEVBOX_REPO`
(this project's checkout) and `$DEVBOX_BASE` (its parent).

## Capabilities

- 40 CPU cores, one RTX 4090, Ubuntu with ROS 2 Humble.
- Some system packages are not installed system-wide; they live in `.deps/overlay`, which `./g1_slam` enters automatically.
- Run with `PYTHONNOUSERSITE=1`.

## Limits

- Link speed is about 50 KB/s. Never transfer large files; send code only.
- devbox reaches GitHub over HTTPS only (no SSH key there), so clone with the
  `https://` URL; an `git@github.com:` URL fails with "Permission denied (publickey)".
  The checkout there is a git clone; pushing to GitHub happens from the local machine.
  `push` overwrites its files with the local commit (via `git archive`) and leaves
  `.git` alone, so edits made only on devbox are lost on the next push.
- Third-party sources are fetched from GitHub by commit (`shared/setup_deps.sh`);
  `G1_GITHUB_MIRRORS` lists mirrors to try instead.
