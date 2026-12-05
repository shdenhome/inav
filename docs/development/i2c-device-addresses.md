# Configurable I2C device addresses — experimental implementation

This work is an intermediate part of the configurable-address project, not full
P0 support. It is enabled only on MATEKH743HD with USB VCP and internal config
flash. Other targets retain the existing initialization path.

## Current supported configuration

The new editor exposes a catalog of 49 compiled logical entries. A catalog row
is not proof that a physical device is fitted or detected. An actual address is
reported after successful native-driver detection.

Writable routes now include BMP280/BME280 (explicit BMP280, multi-baro off),
SPL06 (explicit selection or multi-baro), and QMC5883/LIS3MDL slots in multi-MAG.
The latter retain per-slot bus/address/model calibration binding and require
recalibration after changing address. Single-compass routing remains read-only.
Overrides change INAV's destination address; they do not program the sensor's
own address or configure an address-translating hub.

Other catalog entries remain read-only with explicit reasons. In particular,
INA addresses retain their existing legacy settings as the canonical owner;
Multi-MAG slots outside QMC5883/LIS3MDL remain read-only. SPI
IMUs are not exposed as writable I2C devices. The general registry does not
create new instances or change buses.

Addresses are unshifted 7-bit values `0x08..0x77`. DEFAULT is represented by the
absence of an override. The current conservative board manifest additionally
reserves I2C2 `0x76` and `0x77` for potentially fitted onboard barometers even
when their drivers are deselected. Explicit overrides to these two destinations
are rejected; removing an override to restore DEFAULT is supported. Thus a
translated BMP280 address such as `0x40` is a possible configuration, subject to
all other active reservations and actual wiring. ACK alone is not device identity.

## Applying and preserving settings

The registry is global, sparse and keyed by stable endpoint ID, instance and
physical bus. The validator checks the complete candidate and the relevant
legacy selections/reservations before accepting it. Typed legacy setters build and validate a prospective candidate before writing
live PGs. Rejected edits preserve all fields of the affected command. Writes are disallowed
while armed or while another registry transaction is staged.

Accepted changes update pending state only. The driver continues using the boot
snapshot until a verified save and reboot. Reopening its context, switching
battery profiles or a failed later save must not silently change its address.
A failed override probe has no automatic fallback to DEFAULT.

CLI examples (normal mode):

```text
i2c_device list
i2c_device set barometer.bmp280.main bus=2 instance=0 address=0x40
i2c_device dump
i2c_device diff
i2c_device reset 0x0102 bus=2 instance=0
i2c_device reset all
save
```

The numeric endpoint ID `0x0102` can replace the alias. CLI set/reset do not
write flash by themselves. Generic dump emits a reset before restoring registry
entries. DEFAULT and read-only legacy settings have separate ownership.

Configurator's Sensors tab provides a collapsed address editor, whole-candidate
save, per-entry/all DEFAULT reset, and separate configured/resolved/actual
columns. Its versioned native MSPv2 transaction uses commands `0x2250/0x2251`,
a connection-scoped owner/nonce, expected generations and bounded chunks.
Failures with an unknown outcome require reconnect/readback, not automatic
replay. A successful response means verified persistence, not just receipt.
No automatic I2C scan or live address application is implemented.

## Storage and recovery

PG 1054, version 0 contains a fixed 404-byte little-endian record: schema 1,
topology fingerprint `0x00010001`, up to 64 six-byte entries, and CRC32. The
outer EEPROM record and complete global image are checked separately. Readback
also compares every written PG/profile with desired RAM, so an intact older
image cannot confirm a new save.

A valid old configuration without this PG means DEFAULT. A malformed known PG,
incompatible topology or invalid global image means quarantine. All-erased
flash is also invalid; it cannot safely be distinguished from corruption by
assuming this is the first installation. Normal reset/save does not clear this
state. Boot enters a minimal USB recovery service before normal sensor, motor,
receiver or scheduler initialization. No arming path may bypass quarantine.

Recovery is explicit in the new Configurator. The minimal USB CLI also accepts:

```text
#
status
i2c_device recover
reboot
```

`recover` writes and verifies an empty registry. Reboot is still required; the
current boot remains inhibited. The recovery CLI accepts only help/status/list,
recover and reboot. It does not expose ordinary CLI or motor control.

A persistence fault after a valid startup inhibits subsequent arming while
preserving already running addresses; it does not disarm an already armed craft.
The flash backend does not promise atomic old-or-new rollback after power loss.

## Software verification and limits

Run host checks from the firmware repository:

```sh
python3 src/test/support/i2c_addresses/run_tests.py \
  --configurator ../inav-configurator-i2c-addresses --node node
```

These compile production codec, registry, catalog and MSP code with typed
platform seams under ASan/UBSan. Additional tests extract production CLI,
EEPROM readback, bus initialization, BMP detector and tryArm functions verbatim.
They cover malformed requests, corruption, conflicts, generation/owner/ARM
checks, explicit recovery, lost acknowledgements, no-fallback and immutable
boot addresses. JS interoperability exercises the real Configurator client
against the real C handler. Transport framing, target flash and physical sensor
I/O remain outside this host seam. Arming decision helpers are mocked in the
tryArm matrix; this is not a full flight-mode simulation.

`src/test/support/check_i2c_addresses_syntax.py` can reuse an existing H743HD
build's flags and generated metadata for ARM syntax checks, with the feature
both enabled and disabled. It does not configure or link firmware.

Full firmware/App builds, final image resource budgets, physical USB recovery,
power-loss injection and flight validation have not been performed for this
change. Independent pre-code safety review admitted this bounded slice;
independent review of the final code and the remaining P0 adapters are still
required. Do not treat successful host tests as hardware acceptance.

## Reset and remaining acceptance

A global defaults/reset changes live mixer, RX and calibration. After its
prospective validation, a separate RAM-only reset barrier requires reboot before
new ARM regardless of save success. This is not an integrity quarantine: a
proven old image retains its classification, explicit save retry is possible,
and a new valid boot clears the workflow barrier. Existing motor tests stop;
CLI/MSP motor test and unrelated delayed autosaves are blocked until reboot.
Setup only reports restoration after a positive reset ACK and reconnects after
a separate reboot ACK.

The full-image checkpoint reuses the repository's BSD MAVLink SHA compression
code with static context/padding and the full 32-byte result. It is called only
from the serialized configuration path, not ISR or reentrant code. The revised
internal added-stack design limit is1024 B, with an explicit fixed SHA workspace
exception. Partial object measurements are not a release map or hardware proof;
full linked stack/Flash/RAM and controller watermark remain to be checked.


### Detected devices and the supported catalog (2026-12-04)

The primary list shows successful native-driver detections with the actual physical I2C bus
and address. The supported address-configuration catalog is hidden until the user presses
"Supported devices"; neither viewing nor hiding it sends writes. Detection evidence never
grants address-override capability. The existing approved-driver restriction remains intact.

The optional CAPS feature bit 4 (0x10) enables read-only operation 5 (DETECTED), using
CATALOG's bounded H40 + 24-byte records, at most five per page. Its key instance is the
physical address, and its bus is the actual bus, independent of the catalog template.
Records have caps=12 (read-only + actual-known), state=1, reason=0, no defaults/override,
and resolved=actual=instance. Results are sorted and deduplicated by model/address/bus.
The table holds at most 64 records; overflow is an explicit capacity error, not silent truncation.
There are no new probes, scheduler tasks or flash writes. Supported drivers report only after
their existing detection succeeds; an allocated bus context or an arbitrary bus ACK is not
itself a detection. Driver evidence retains the identity guarantees of each existing driver.
Detection at startup is not a live health check. Disabled drivers and unknown device models
are not scanned. In recovery, drivers have not run and DETECTED intentionally returns empty.

New Configurator falls back to actual-known catalog rows with an explicit partial-coverage
notice when firmware lacks this feature. Existing firmware and Configurator binaries need
rebuilding to include these changes; no hardware validation is implied by host tests.


### SPL06 and multiple QMC5883/LIS3MDL address routes

SPL06 supports a destination override when selected explicitly or in multi-baro.
With multi-MAG enabled, logical slots at native 0x0d (QMC5883) and 0x1c/0x1e
(LIS3MDL) support independent destination overrides on each configured bus.
These slots use endpoint 0x02f0 and retain their original slot number when moved.
An overridden slot pins its model and does not fall back to another driver or its
DEFAULT destination on failure. Device ID/calibration remains bound to actual
bus/address/model; changing an address requires recalibration. Other compass
calibrations remain untouched. Single-compass mode retains its existing read-only
restriction; enable multi-MAG for individually calibrated compass routes.

The detected row links to the corresponding editable catalog entry. Conflict
validation, immutable boot routes, explicit verified Save/reboot and reserved
onboard destinations remain enforced. This does not reprogram the physical
sensor address; the sensor/hub must already answer at the chosen address.
