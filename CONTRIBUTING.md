# Contributing to Chrono

Thank you for your interest in Chrono. This page explains how to report bugs and which pull requests we accept. For questions about using Chrono, please use the [user forum](https://groups.google.com/g/projectchrono).

## Reporting bugs: open an issue, not a pull request

If you find a bug in Chrono, please report it as a [GitHub issue](https://github.com/projectchrono/chrono/issues/new/choose), using the *Bug report* template.

We do not merge pull requests that fix a single bug or make a small, isolated change to existing Chrono code or documentation, and we close such pull requests. The Chrono development team reviews every reported problem; where a change is needed, we make it ourselves and credit the reporter in the commit.

We handle such changes ourselves for several reasons:

- The bug may be real, but the proposed fix is often incomplete or wrong. The same error is left in place elsewhere, or the change breaks something that works today (other modules that rely on the code, other integrators or solvers, existing tests).
- A local patch misses the larger picture. The same problem often appears in several classes or modules, and the right fix may be a refactoring that removes its cause and makes the local patch unnecessary.
- The work may already be underway, on a feature branch not yet merged into `main`, or part of a larger planned development.
- Reviewing a fix takes the same work as writing it. We have to reproduce the bug, look for the same pattern across Chrono, and check the change against ongoing work and our conventions.

### What a bug report should contain

- The Chrono commit you tested (preferably the current `main`) and your platform.
- The expected and the actual behavior, with numbers. Avoid vague terms such as "wrong result".
- A minimal, standalone program that reproduces the problem and that you have run yourself. The less effort it takes to reproduce a bug, the sooner it gets fixed.
- A suggested fix, if you have one, described in the issue text (a code snippet is fine).

Please report one bug per issue (or one group of clearly related defects), and search the existing issues first. If you use automated tools, including coding agents, to find problems, make sure the bug is real and that your program reproduces it before you report it.

## Pull requests

Pull requests are welcome for new features, models, and demos. Documentation changes are welcome when they are substantial (for example, a new manual page or tutorial) or part of a substantial code pull request of a kind we accept. Please report smaller documentation problems, such as typos or broken links, as issues. For anything substantial, please open an issue first to discuss its scope and design, so that the work fits ongoing development.

When you submit a pull request:

- Use the matching template in [`.github/PULL_REQUEST_TEMPLATE/`](.github/PULL_REQUEST_TEMPLATE/) and fill in its sections, including authorship and the licensing statement (Chrono is distributed under the BSD-3-Clause license).
- Base it on the current `main` and keep it focused on one feature.
- Follow the coding style in [`.clang-format`](.clang-format), and format only the lines you changed.

## Coding agents

[`AGENTS.md`](AGENTS.md) describes the repository for coding agents. The rules on this page apply to work prepared with an agent as well: when an agent finds a bug in Chrono, it should help you file an issue report, not a pull request.
