# Vendored timezone lookup

`tz.js`, `LICENSE`, and `package.json` are unmodified files from
[@photostructure/tz-lookup 11.8.0](https://github.com/photostructure/tz-lookup/tree/11.8.0).
The library is distributed under CC0-1.0; retain the included license.

SHA-256 of `tz.js`:
`a08388e1ee9286a80f5d00614f8bdd2024e8399e114559d3d2611e2eee6499a0`.

The library estimates an IANA timezone from latitude/longitude using compressed
timezone-boundary-builder data. Results can be inaccurate near timezone borders.
The dashboard applies the browser's IANA timezone rules, including daylight saving,
to the device hardware clock's UTC timestamp. It never changes the firmware's
timezone or PTP timescale, and makes no external requests for position or timezone.

The build compresses `tz.js` into its build directory and embeds it in flash.
`GET /timezone.js?v=11.8.0` serves it with gzip encoding. When updating the pinned
library, update the version in `index.html`, then run these from the repository root:

```text
node src/PTP/Master/tools/embed-status.cjs
node src/PTP/Master/tools/verify-ui.cjs
```
