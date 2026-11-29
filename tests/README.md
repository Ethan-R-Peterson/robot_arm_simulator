# Tests

Run the complete suite from the project root:

```sh
make test
```

The runner discovers `test_*.py` files and starts temporary runtimes on unused
local ports. Temporary directories are used for saved choreography drafts.

`browser_smoke.py` is an optional Playwright check. It is not part of
`make test` and requires Playwright and Chromium to be installed separately.
