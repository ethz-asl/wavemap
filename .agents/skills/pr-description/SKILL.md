---
name: pr-description
description: >-
  Drafts the title, description and reviewer notes of a wavemap pull request, following the repository's PR template.
  Reads the diff and its history, asks the author what the code can't tell, and returns a draft to review. Use when
  asked to write, draft, update or review a PR title or description, or to open a PR.
---

# Writing a wavemap PR description

PRs are squash-merged, so the title and description become the commit message on `main`. Write them for someone who reads the git history in a few years: what was wrong, what changed, how it affects users and how it was checked.

Base every statement on the diff, the history, results from this session or the author's answers. Never invent a motivation, alternative, measurement or test.

## Workflow

1. Read `.github/pull_request_template.md`. If it differs from this skill, follow the template.
1. Gather context before asking anything:
   - Read the commits and the full diff against the PR's base: `git log <base>..HEAD` and `git diff <base>...HEAD`. The base is usually `origin/main`. If it's another feature branch, also read that branch's PR.
   - Look up the history of the changed code with `git log --oneline -- <paths>` and `gh pr list --state all --search '<keyword>'`.
   - Read linked issues. When updating an existing PR, also read its current description and comments, and keep what's still correct.
1. Write a draft. Mark gaps with `TODO(author): <question>` instead of guessing.
1. Ask about the gaps in one batch of at most four questions. Suggest the answers you consider likely, and skip what the code already answers.
1. Show the title and description in a fenced `markdown` block, with the reviewer notes separately. Revise until the author approves.
1. Only create or edit the PR, or post comments, when asked. Write the description to a temporary file outside the repository and pass it with `gh pr create --title <title> --body-file <file>` or `gh pr edit <number> --body-file <file>`.

Questions that the code often can't answer:

- What prompted the change: a failing build, wrong map values, a user's report or a planned feature?
- Were other approaches tried or considered, and why were they rejected?
- What was tested beyond CI, on which setup, sensor or dataset, and with what result?
- Who is affected by a change in behavior, and how should they migrate?

## Title

- Use the imperative mood and sentence case, without a trailing period, prefix or branch name.
- Start with a verb and name the concrete change: "Fix image bounds of PinholeCameraProjector", not "Fix projector bug".

## Description

Keep the template's four headers, in this order, and delete all its hints.

### Problem

- Start with what is wrong or missing and its concrete consequence, such as wrong map values, a crash or a slow build. Don't describe the solution yet.
- Explain the root cause if it's known, and quantify the problem where possible.
- For bugs, say what is affected, and what isn't if readers might worry: "Wavemap's integrators don't use these values, so maps aren't affected."
- Link related issues: "Fixes #123".

### Solution

- Open with the main change in the imperative: "Replace ...", "Limit ...", "Compute ...". Stay at a high level, since the diff shows the details.
- Explain decisions that aren't obvious, and name their trade-offs.
- Mention an alternative only if a reviewer is likely to suggest it, with the reason for not choosing it.
- State known limitations and what is left for later.
- Introduce small related changes with "Also ...". Use a list only for several independent changes.

### User-facing changes

- Describe what users of the C++ library, `pywavemap` or the ROS1 interface will notice: APIs, parameters, defaults, build options, dependencies and behavior, including changed map values. This text is reused in the changelogs, so it must make sense on its own.
- The Python and ROS1 interfaces use the C++ library. Check whether a C++ change also reaches their users.
- Delete the interfaces that aren't affected. Combine those that share a change, as in "C++ and ROS1:".
- Start breaking changes with `**Breaking:**` and show how to migrate, with a before-and-after code block if code or configs must change. Changes to the `.wvmp` format are breaking too.
- Write "None" instead of the list if users won't notice anything, as for most changes to CI, tests and internal code.

### Testing

- Write "CI" if CI covers everything.
- Otherwise, state in the past tense what was checked beyond CI, on which setup and with what result. Name what matters for the result, such as the OS, compiler, build type, sensor or dataset.
- For bug fixes, say whether the regression test fails without the fix.
- For performance or accuracy changes, give numbers before and after, the CPU and the build type. Measure performance in Release mode.
- Say what is still untested: "Not tested in a catkin workspace." Never present planned tests as done.

## Reviewer notes

Put anything that only matters during the review in PR comments, ideally on the corresponding lines. Keep it out of the description. Draft a comment if any of these apply:

- Where to focus, and which changes are mechanical.
- Open questions, and PRs that this one builds on or that follow it.
- Steps for maintainers, such as updating the required checks after renaming a CI job.
- That a breaking change must wait for the next breaking release.
- Links to CI runs, long logs, benchmark commands, plots and screenshots. Ask the author for images you can't produce.
- "No docs need to change", with the reason if it isn't obvious.

## Style

- Use plain, factual American English. Avoid hype, emoji and filler such as "This PR aims to".
- Use "we" for the project's decisions.
- Put identifiers, paths, commands and options in backticks.
- Don't wrap lines within a paragraph. GitHub wraps them when merging.
- Keep it short. A small fix needs one or two sentences per section, and most descriptions stay under 1,200 characters. Cut whatever the diff already shows.
- The repository is public. Leave out internal links, and don't name companies, users or unpublished work without the author's confirmation.

## Examples

A bug fix (#120), titled "Fix image bounds of PinholeCameraProjector":

```markdown
# Problem

`getMinImageCoordinates()` and `getMaxImageCoordinates()` return wrong values for `PinholeCameraProjector`. Its constructor computes them with `indexToImage()`, which reads members that aren't initialized yet at that point.

Wavemap's integrators don't use these values, so maps aren't affected.

# Solution

Compute the bounds directly from the image's size. The other projectors already do this correctly.

# User-facing changes

- C++: Fix the minimum and maximum image coordinates returned by `PinholeCameraProjector`.

# Testing

Added a regression test for all image projectors. Without the fix, it fails for the pinhole camera with GCC 11, 13 and 15.
```

For other kinds of changes, read a similar PR with `gh pr view <number> --json title,body,comments`:

| Kind of change | PR |
|---|---|
| Breaking change with migration example | #101 |
| Changed default | #112 |
| Performance, with numbers | #128 |
| Rejected alternative | #129 |
| Several related changes | #105 |
| Flaky or incorrect test | #131, #122 |
