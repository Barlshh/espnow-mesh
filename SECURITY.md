# Security policy

## Supported versions

Only the `main` branch is maintained. Fixes are not backported.

## Reporting a vulnerability

Please report security problems privately through GitHub: open the
**Security** tab of this repository and choose **Report a vulnerability**.
Do not open a public issue for them.

Include what you found, how to reproduce it and which role is affected
(hub, repeater, sensor). I will reply as soon as I can; this is a hobby
project, so please allow a few days.

## Known limitations

Some weaknesses are known and documented by design, not bugs to report.
See [Security model](README.md#security-model) in the README: mesh traffic
is neither encrypted nor authenticated, and the hub's web UI is plain HTTP.
