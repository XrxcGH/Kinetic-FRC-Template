# Contributing to the Kinetic FRC Template

Thank you for helping. This repository is a starter robot project that FRC teams copy to begin their own code, so a change here reaches every team that starts from it. Keep it readable for a student, and generic enough for any robot the Hardware block can describe.

Using the template for your own team? You do not need this file. Start with [Start here](README.md#start-here) in the README.

## Before you start

- Read the [Code of Conduct](CODE_OF_CONDUCT.md).
- For anything larger than a small fix, open an issue first so we can agree on the change.
- Report security problems, and anything that makes a robot move when it should not, privately as [SECURITY.md](SECURITY.md) says, never in a public issue.

## Set up

Install WPILib 2026 (it brings VS Code and the Java the build uses), as steps 1 to 5 of [Start here](README.md#start-here) describe. [`gradle.properties`](gradle.properties) points Gradle at the Java of a Windows WPILib install; on macOS, on Linux, or with WPILib somewhere else, see [Placeholders and your team number](README.md#placeholders-and-your-team-number). Then, from the repository root:

```sh
./gradlew build           # compile, then run every unit test
./gradlew test            # the unit tests only
./gradlew simulateJava    # the WPILib Sim GUI, with physics
```

On Windows PowerShell, use `.\gradlew`. The first build needs internet to download the vendor libraries. The Build workflow runs `./gradlew build` on every push and pull request.

## Rules for changes

- **Keep `./gradlew build` passing**, and add or update tests with the change.
- **Hardware goes through the Hardware block.** A new motor, module, sensor, or backend is a catalog entry the boot check knows, with a test, never a special case in one mechanism.
- **Safety checks stay strict.** Do not weaken the boot check, the swerve calibration refusal, the live tuning clamps and field lockout, or the CAN ID check to make something run.
- **One tuning contract.** A change to the `/Tuning/` keys or their metadata updates [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md) and the tests that pin the keys, in the same change.
- **Any FRC team.** No team's names, numbers, or robot data: the template ships placeholders, and its team number is 0.
- **Words follow the house style:** American English, the Oxford comma, no exclamation points, and no em or en dashes, in the README, the comments, and the text the Driver Station and dashboards show.
- **Update the docs.** A change a team can see updates the README and adds a line under **Unreleased** in [`docs/changelog.md`](docs/changelog.md) (add the heading when it is not there).

## Pull requests

The maintainer, Eric Dean, reviews every pull request. Pull requests merge with a merge commit only (squash and rebase merging are off), so your commits stay in the history as you wrote them: keep them few, and group related changes into one commit. `main` always builds, and every release is tagged on it.

## Commit messages

One line, `KEYWORD: Sentence-case summary`, with no period at the end. The summary says what a team sees, not how the code changed. The keywords:

| Keyword | Use it for |
|---|---|
| `ADD` | Something new: a mechanism, a catalog entry, a test, or a file |
| `UPDATE` | A change to something that exists, or a dependency |
| `FIX` | A bug fix |
| `DOCS` | Documentation only |
| `TEST` | Tests only |
| `BUILD` | The build or CI |
| `REMOVE` | Deleting a feature, a file, or an option |
| `MERGE` | A merge commit: `MERGE: <branch> into <branch>` |

For example: `ADD: Measure swerve encoder offsets and module inversions in Test mode and refuse to drive without them`.

## Sign your work (DCO)

This template uses the [Developer Certificate of Origin](https://developercertificate.org/) instead of a contributor license agreement. Every commit in a pull request from an outside contributor must carry a sign-off line:

```
Signed-off-by: Your Name <your email address>
```

`git commit -s` adds it from your git settings. A check on each pull request confirms it. If the check fails, run `git commit --amend -s` for the last commit (or `git rebase --signoff main` for every commit on your branch), then push again with `git push --force-with-lease`.

By signing off, you certify that you wrote the change or have the right to submit it under this repository's license, the [Apache License 2.0](LICENSE).
