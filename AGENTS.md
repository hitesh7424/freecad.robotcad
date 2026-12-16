# Workspace Rules

## Version Bump Before Pushing

Before pushing changes to GitHub (`git push`), always bump the version:

1. Increment `<version>` and update `<date>` in `package.xml`.
2. Add a matching release section at the top of `CHANGELOG.md` summarizing the changes.
3. Commit the version bump before running `git push`.
