# Contributing

Issues and pull requests are welcome.

- **Bugs**: a file that fails to read is the most useful report there is. Attach it (or the first
  few kilobytes, or the header) and say which program wrote it.
- **Pull requests**: `cargo fmt`, `cargo clippy --all-targets -- -D warnings` and `cargo test`
  (with and without `--no-default-features`) must pass; CI runs them on Linux, Windows and macOS.
- **Robustness is a feature**: a reader must return `Err`, never panic, on a corrupt or truncated
  file. A new reader comes with a test that feeds it one.
- **Dependencies**: the crate has two. A third needs a good reason.

By contributing you agree that your contribution is dual-licensed under MIT or Apache-2.0, as the
crate is.
