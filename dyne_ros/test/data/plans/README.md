# Plans made by dyne, for the plan monitor's tests

Generated, not written by hand; no devices or addresses of real machines.

The dyne commit these plans come from is pinned in `DYNE_COMMIT` here (`bd61ae5`). It is separate from the
repository's `DYNE_COMMIT`, which pins the devices' MQTT messages. The plan format is read as pena-meta's contract
for `plan.json` version 1 says: check the version, ignore fields not known, never write the file.

## `heat3/`

The heat example of dyne's guide (`docs/en/split-with-dyne.md`, the map with a microcontroller in place of the third
computer), made with dyne at `bd61ae5` (main, 2027-01-02):

```sh
cargo build --release -p dyne-split --bin dyne
dyne partition problem.toml --devices device.yaml -o out
```

Kept from `out/`: `plan.json`, `resource.yaml`, and the copies of the inputs (`problem.toml`, `device.yaml`). Left out:
`parts/` (the parts themselves, one of them a 17 kB WebAssembly module), `fallback/`, `graph.dcg`, `healing.yaml`.
`dyne partition` printed:

```text
out: 3 parts, 3 interfaces, global component: none
part 0 on desk: 99 units
part 1 on lab: 83 units
part 2 on shelf: 10 units
fallback plans for the loss of a device: 3 of 3, in fallback/; no state is saved (--recovery rollback saves it)
```
