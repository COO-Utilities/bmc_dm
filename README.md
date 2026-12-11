# bmc_dm

[![TeamCity](https://img.shields.io/github/checks-status/COO-Utilities/bmc_dm/main?label=TeamCity)](http://plum.caltech.edu:8112/buildConfiguration/CooUtilities_bmc_dm) [![version](https://img.shields.io/github/v/tag/COO-Utilities/bmc_dm?sort=semver&label=version)](https://github.com/COO-Utilities/bmc_dm/tags) ![python](https://img.shields.io/badge/python-%E2%89%A53.12-blue) <!-- teamcity-status -->

Python driver for Boston Micromachines (BMC) deformable mirrors (DMs), built on BMC's
DM-SDK and `hardware_device_base`. Each mirror is one folder under `configs/`: a short
TOML file with BMC's profile and map, the actuator map and the flats beside it. The SDK
reads the profile and map from that folder, so one machine can drive several mirrors,
one controller per config (section 4.8). The quick start below takes you from a mirror's
files to a running mirror; everything after it is reference.

## Quick start

### What you need

| File | What it is | Where it comes from |
| --- | --- | --- |
| `<serial>.dm`, e.g. `30CW009#052.dm` | The mirror's profile, read by BMC's SDK | BMC, with the mirror |
| The `.map` the profile names, e.g. `KILO648.map` | Which driver channel feeds each actuator | BMC, with the mirror, unless the SDK ships it |
| `actuator_map.txt` | Which actuator sits at which cell of the mirror's square grid | You; for BMC's circular kilo-DMs, generate it in step 3 |
| A flat, e.g. `flat.npy` | The command that makes the mirror optically flat, as a square grid | Measured on your optical setup |

Also: an Ubuntu 26.04 machine and `dm-sdk-4.1.3-ubuntu26.tar.gz`, BMC's DM-SDK patched
for Ubuntu 26.04. Steps 1 and 2 are done once per machine, step 3 once per mirror.

### Step 1: install BMC's SDK

Check whether the mirror uses USB or PCIe: the profile's `type` line says `type=0` for
USB, `type=1` for PCIe.

```bash
python3 -c "import sys; print(bytes(b if b == 10 else b ^ 0x83 for b in open(sys.argv[1], 'rb').read()).decode())" 30CW009#052.dm
```

Then build and install the SDK. Extract it into a path **without spaces**, or the build
fails. For PCIe, use the `--pcie` variants and install the kernel headers.

```bash
sudo apt install build-essential qtbase5-dev qt5-qmake liblog4cxx-dev \
  libboost-dev libncurses-dev libpython3-dev zlib1g-dev libusb-1.0-0-dev \
  swig libopencv-dev libtbb12 libatlas3-base
sudo apt install linux-headers-$(uname -r)    # PCIe only

mkdir -p ~/src && tar xzf dm-sdk-4.1.3-ubuntu26.tar.gz -C ~/src
cd ~/src/dm-sdk-4.1.3-ubuntu26
./build.sh                                     # PCIe: ./build.sh --pcie
sudo ./install.sh                              # PCIe: sudo ./install.sh --pcie
```

For USB, unplug and replug the mirror's driver once so the new permissions apply.

### Step 2: install this driver

```bash
git clone git@github.com:COO-Utilities/bmc_dm.git
cd bmc_dm
python3 -m venv .venv          # the system python3, which the SDK was built for
source .venv/bin/activate
pip install -e ".[zernike]"
echo "/opt/Boston Micromachines/lib/python3" \
  > "$(python -c 'import site; print(site.getsitepackages()[0])')/bmc_sdk.pth"
python -c "import bmc; print(bmc.BmcDm().version_string())"    # prints 4.1.3
```

### Step 3: make the mirror's config folder

A config folder holds a short TOML file and every file for that mirror beside it. (For
the Sight mirror it already exists: use `configs/sight/sight.toml` and skip this step.)

```bash
mkdir -p configs/my_dm/flats
cp /path/to/30CW009#052.dm /path/to/KILO648.map configs/my_dm/   # keep BMC's file names
cp /path/to/flat.npy configs/my_dm/flats/flat.npy
cp /path/to/actuator_map.txt configs/my_dm/actuator_map.txt
```

For a BMC circular kilo-DM, generate the actuator map instead of copying it (28 for a
648-actuator mirror, 34 for 952):

```bash
python -c "import numpy as np; from bmc_dm import ActuatorMap; np.savetxt('configs/my_dm/actuator_map.txt', ActuatorMap.circular(28).indices, fmt='%4d')"
```

Write `configs/my_dm/my_dm.toml`:

```toml
[dm]
serial_number = "30CW009#052"   # the profile's file name without .dm

[limits]
minimum = 0.0                   # no actuator is ever sent less than this
maximum = 0.8                   # or more than this (the hardware range is 0 to 1)

[flats]
flat = "flats/flat.npy"         # the only flat, so set_flat() and pokes use it

[sdk]
pcie_card = 1                   # PCIe only: the card the mirror is cabled to, from 1
```

Check the config without touching the mirror. It also decodes and checks BMC's profile
against the actuator map and the folder; a problem raises `ConfigError` naming the file:

```bash
python -c "from bmc_dm import BmcDmController; BmcDmController('configs/my_dm/my_dm.toml', log=False)"
```

### Step 4: run the mirror

```python
import numpy as np
from bmc_dm import BmcDmController, actuators, letter_f, zernike

dm = BmcDmController("configs/my_dm/my_dm.toml")
dm.connect()  # opens the mirror; sends nothing
dm.set_flat()  # apply the flat

dm.poke(letter_f, -0.1)  # flat - 0.1 on an F: check the orientation on the camera
dm.poke(actuators, -0.1, indices=[0, 100])  # flat - 0.1 on actuators 0 and 100
dm.poke(zernike, 0.2, noll=5)  # flat + 0.2 x astigmatism
dm.add(zernike, 0.05, noll=4)  # plus 0.05 x focus, on top of the last command
dm.set_surface(np.full(dm.actuator_map.shape, 0.4))  # any square grid of values
dm.flash_edge()  # blink the pupil edge for 12 s, then back to the flat
print(dm.get_surface())  # the last command sent

dm.disconnect()  # the SDK zeroes the mirror as it closes
```

In the next session, pick up where the last one left off:

```python
from bmc_dm import BmcDmController

dm = BmcDmController("configs/my_dm/my_dm.toml")
dm.connect()
dm.restore()  # send the previous session's last command again
```

### Good to know

- **Units:** commands run from 0 to 1. Every command is clipped to `[limits]` before it
  is sent, with a warning. `poke` amplitudes are in the same units, on unit-sized
  patterns.
- **Actuators** are numbered from 0.
- **Disconnecting zeroes the mirror**, and so does exiting Python: the mirror holds a
  shape only while it stays connected. Every command is saved as `last_command.npy` in
  the config folder, so `restore()` can bring it back.
- **The driver cannot measure the mirror**: `get_surface()` is what was commanded, not
  what the mirror does.
- **Status:** `print(dm.status_report().summary())` shows whether the mirror is off,
  zeroed or holding a shape, and that shape's range (see
  [5.7](#57-status-logging-and-threads)).
- **Errors:** `DMError` for the SDK or the connection, `ValueError` for bad input,
  `ConfigError` for a bad config. See [troubleshooting](#12-troubleshooting) for fixes.
- **No mirror yet?** [Section 11](#11-trying-it-without-a-mirror) runs everything on the
  SDK's dummy driver.
- **Several mirrors?** One config folder each, one controller each
  ([4.8](#48-several-mirrors-on-one-machine)).

## Reference

1. [The mirror's files](#1-the-mirrors-files)
2. [Install](#2-install)
3. [Concepts](#3-concepts)
4. [Config folder](#4-config-folder)
5. [Controller reference](#5-controller-reference)
6. [Pattern functions](#6-pattern-functions)
7. [ActuatorMap](#7-actuatormap)
8. [Errors and logging](#8-errors-and-logging)
9. [How the SDK behaves](#9-how-the-sdk-behaves)
10. [The Sight config](#10-the-sight-config)
11. [Trying it without a mirror](#11-trying-it-without-a-mirror)
12. [Troubleshooting](#12-troubleshooting)
13. [Development](#13-development)

## 1. The mirror's files

Every mirror needs these files, all in its config folder. Everything else is software
(section 2) or settings in a short TOML file that ties them together (section 4, or quick
start step 3).

| | File | What it says | Where it comes from | Where it goes | Needed? |
| --- | --- | --- | --- | --- | --- |
| 1 | `actuator_map.txt` | Which actuator sits at which cell of the mirror's square grid | Written once per mirror layout; BMC's circular kilo-DMs can be generated (below) | Bundle folder, beside the TOML | Yes |
| 2 | Flat, e.g. `flats/Sight_INST_flat.npy` | The command that makes this mirror optically flat | Measured on your optical setup, e.g. with a wavefront sensor | Config folder, named in `[flats]` | For a flat mirror, yes; the driver also runs without one (pokes then start from zeros) |
| 3 | Profile, `<serial>.dm`, e.g. `30CW009#052.dm` | The mirror and its driver electronics, for the SDK | BMC, with the mirror; one per serial number | Config folder, beside the TOML | Yes: the config does not load without it |
| 4 | BMC's channel map, e.g. `KILO648.map` | Which driver channel feeds each actuator, for the SDK | BMC, with the mirror (the SDK ships maps for its standard mirrors) | Config folder, beside the TOML | When the profile names one (every PCIe profile does) |

### 1.1 Actuator map

A plain text grid of integers: each cell holds the number of the actuator at that
position (counted from 0, in BMC's actuator order), `-1` where there is no actuator. It
lets the driver draw patterns on the grid and send them in the order the SDK expects.
Full format in [section 4.3](#43-actuator-map-actuator_maptxt). For BMC's circular
kilo-DMs (648 actuators on 28 x 28, 952 on 34 x 34), generate it:

```python
import numpy as np
from bmc_dm import ActuatorMap

np.savetxt("actuator_map.txt", ActuatorMap.circular(28).indices, fmt="%4d")
```

Do not confuse it with BMC's `.map` file (row 4). That one maps driver channels to
actuators (the wiring) and is used inside the SDK only.

### 1.2 Flat

A `side x side` numpy surface (`.npy`), or a vector of one value per actuator in BMC's
text format (`.txt`), with values from 0 to 1. A flat belongs to one mirror on one
optical setup, so measure it there. A config can hold several, each with a name;
the one named by `default_flat` (or the only one) is applied by `set_flat()` and is the
base for every poke. Format in [section 4.4](#44-flats).

### 1.3 Profile (`.dm`)

BMC's description of the mirror: interface type (USB or PCIe), actuator count, voltage
limits, the wiring map to use and any inactive actuators. The SDK reads it when
`connect()` opens the mirror, finding it by serial number, so keep BMC's file name. The
file is encoded (each byte XOR-ed with `0x83`); never edit it, but you can read it:

```python
from pathlib import Path
from bmc_dm import Profile

print(dict(Profile.read(Path("configs/sight/30CW009#052.dm")).entries))
```

Loading a config reads the serial's profile and refuses it, before any hardware is
touched, when it has a key the SDK does not know, a `type` other than USB (0), PCIe (1) or
dummy (2), a `size` other than the actuator map's, a `vlim` above `maxv` (the DAC counts
would overflow), a map or calibration file missing from the folder, or PCIe driver
settings that disagree (the SDK only warns about those, then writes them to the card).
A PCIe profile also needs `[sdk] pcie_card`. A calibration table, if BMC supplied one, goes
in the config folder too; this driver does not use it otherwise.

## 2. Install

The quick start's steps 1 and 2 in detail. You need:

- the BMC DM-SDK, with its Python module `bmc`
- your mirror's config folder, with BMC's profile (`<serial>.dm`) and map in it
- Python 3.12 or newer, the same Python the SDK's module was built for
- this driver, which pulls in numpy, `hardware_device_base` and optionally poppy

### 2.1 BMC DM-SDK (suggested: the Ubuntu 26.04 build)

Any DM-SDK 4.x install works as long as `import bmc` works in the driver's Python. On
Ubuntu 26.04 the suggested source is `dm-sdk-4.1.3-ubuntu26.tar.gz`: BMC's DM-SDK 4.1.3
source, patched to build with Ubuntu 26.04's compilers and libraries, Python 3.14 and
kernel 7.x. It replaces BMC's `.run` installer, which targets Ubuntu 18.04. The
`README.md` inside the tarball lists every change made to BMC's source.

1. Install the build prerequisites:

   ```bash
   sudo apt install build-essential qtbase5-dev qt5-qmake liblog4cxx-dev \
     libboost-dev libncurses-dev libpython3-dev zlib1g-dev libusb-1.0-0-dev \
     swig libopencv-dev libtbb12 libatlas3-base
   sudo apt install linux-headers-$(uname -r)   # PCIe interface card only
   ```

2. Extract the tarball into a folder **whose path has no spaces**. The SDK's build files
   do not quote paths, so a space anywhere in the path breaks the Python (SWIG) step and
   the install stops:

   ```bash
   mkdir -p ~/src
   tar xzf dm-sdk-4.1.3-ubuntu26.tar.gz -C ~/src
   cd ~/src/dm-sdk-4.1.3-ubuntu26
   ```

3. Build (no sudo needed). Add `--pcie` only for the PCIe interface card:

   ```bash
   ./build.sh            # USB drivers (Multi, Mini)
   ./build.sh --pcie     # also the PCIe kernel module
   ```

4. Install into `/opt/Boston Micromachines`:

   ```bash
   sudo ./install.sh          # USB
   sudo ./install.sh --pcie   # PCIe card
   ```

   This installs the libraries, programs, headers, examples, the Python module
   (`/opt/Boston Micromachines/lib/python3/bmc`), and BMC's generic profiles, maps,
   shapes and calibration tables. It registers the library folder with `ldconfig` and
   installs udev rules, so using the mirror needs no root access. Existing profiles are
   never overwritten.

5. Nothing of your mirror's goes into `/opt`: the driver points the SDK at the mirror's
   config folder for its profile, map and calibration (section 4). For a USB driver,
   unplug and replug it once so the new udev permissions apply.

PCIe notes: the kernel module is built for the running kernel, so rerun
`./build.sh --pcie && sudo ./install.sh --pcie` after every kernel update. If `modprobe`
fails with "Key was rejected by service", Secure Boot is blocking the unsigned module:
disable Secure Boot or sign the module with a MOK key.

### 2.2 The driver

```bash
git clone git@github.com:COO-Utilities/bmc_dm.git
cd bmc_dm
python3 -m venv .venv            # use the system python3 the SDK was built with
source .venv/bin/activate
pip install -e ".[zernike]"      # zernike (poppy) is needed for Zernikes and turbulence
pip install -e ".[dev,zernike]"  # instead, to also run the tests and linters
```

`hardware_device_base` installs from GitHub, so the machine needs access to
`github.com/COO-Utilities`.

Make the SDK's Python module visible inside the venv (once per venv):

```bash
echo "/opt/Boston Micromachines/lib/python3" \
  > "$(python -c 'import site; print(site.getsitepackages()[0])')/bmc_sdk.pth"
```

### 2.3 Check the install

```bash
python -c "import bmc; print(bmc.BmcDm().version_string())"   # prints 4.1.3
python -c "from bmc_dm import BmcDmController; BmcDmController('configs/sight/sight.toml', log=False)"
```

The first line loads the SDK without touching the mirror. The second loads and checks the
Sight config folder, BMC's profile included, also without hardware.

## 3. Concepts

**Commands are normalized.** Every actuator takes a value from 0 to 1, BMC's normalized
range; the SDK converts it to a voltage using the mirror's profile. Every command is
clipped to the config's soft limits (Sight: 0.0 to 0.98) before it is sent, and a warning
gives the number of values clipped.

**Vectors and surfaces.** A command is either:

- a *vector*: one value per actuator, `num_actuators` long, in BMC's actuator order (the
  order the SDK expects); index `i` is actuator `i`, counted from 0;
- a *surface*: a square `side x side` grid as the mirror is laid out. Cells without an
  actuator are ignored when a surface is sent and are 0 in surfaces the driver returns.

**The actuator map** links the two. It says which actuator sits at each grid cell, so
patterns can be drawn on the grid and sent in BMC's order. See
[Actuator map](#43-actuator-map-actuator_maptxt).

**Flats** are surfaces stored in the config folder that make the mirror optically flat. One of
them is the *default flat*: `set_flat()` applies it, and pokes are made on top of it unless
you pass another `bias`.

**The last command** is saved in the config folder as `last_command.npy` after every command, and
loaded on the next `connect()`. It is the driver's memory of the mirror's shape across
sessions, because the SDK can neither read the mirror back nor keep its shape after
closing (see [How the SDK behaves](#9-how-the-sdk-behaves)).

## 4. Config folder

### 4.1 Layout

Everything for one mirror sits in one folder:

```
configs/sight/
  sight.toml           settings (any name)
  30CW009#052.dm       BMC's profile, named after the serial; read by the SDK from here
  KILO648.map          BMC's channel map, named in the profile; read by the SDK from here
  actuator_map.txt     required, always this name
  flats/Sight_INST_flat.npy  ...   flats, under the optical team's names, listed in the TOML
  shapes/              other shapes, found by file name; not listed in the TOML
  last_command.npy     written by the driver (git-ignored)
```

Load it by passing the TOML path to `BmcDmController` (or to `DMConfig.load`). The whole
folder is checked when it loads, BMC's profile included, before any hardware is touched;
any problem raises `ConfigError` naming the file.

### 4.2 TOML reference

```toml
[dm]
name = "Sight DM"
serial_number = "30CW009#052"
default_flat = "inst"

[limits]
minimum = 0.0
maximum = 0.8

[flats]
inst = "flats/Sight_INST_flat.npy"
quick = "flats/SightDM_2024Oct4_QuickFlat.npy"

[sdk]
pcie_card = 1

[log]
file = "logs/bmc_dm.log"
```

| Key | Type | Required | Default | Meaning |
| --- | --- | --- | --- | --- |
| `[dm] name` | string | no | TOML file name without `.toml` | Name used in log messages |
| `[dm] serial_number` | string | no | none | BMC serial (11 characters); `connect("...")` overrides it, and one of the two is required |
| `[dm] default_flat` | string | no | the only flat, if `[flats]` has exactly one | Flat used by `set_flat()`, `initialize()` and as the default bias; must be a name in `[flats]` |
| `[limits] minimum`, `maximum` | number | yes | | Soft limits; `0 <= minimum < maximum <= 1` |
| `[flats] <name>` | string | no | no flats | File in the config folder: `.npy` surface or `.txt` vector (see 4.4) |
| `[sdk] profiles_path` | string | no | the TOML's folder | Folder holding `<serial>.dm` |
| `[sdk] maps_path` | string | no | the TOML's folder | Folder holding the `.map` the profile names |
| `[sdk] calibrations_path` | string | no | the TOML's folder | Folder holding the calibration the profile names, if any |
| `[sdk] pcie_card` | integer | for a PCIe profile | none | The PCIe card the mirror's driver box is cabled to, counted from 1 (`/dev/bmc_mdrv0` is card 1) |
| `[log] file` | string | no | `bmc_dm_<TOML name>.log` in the working folder | Log file; its folder is created if missing |

Rules:

- Unknown sections or keys, and values of the wrong type, are errors (catches typos).
- Numbers may be written as integers (`maximum = 1`); booleans are not numbers.
- Relative paths resolve against the TOML's folder; `~` expands to the home folder.
- Leave out the `[sdk]` folders when BMC's files sit beside the TOML. A folder that does
  not exist is an error: the SDK would otherwise fall back to `/opt` without a word.

### 4.3 Actuator map (`actuator_map.txt`)

A square grid of integers, whitespace separated, one grid row per line. Each cell holds
the vector index of the actuator at that position, or `-1` where there is no actuator.
Every index from 0 to N-1 must appear exactly once. Lines starting with `#` are comments.

```
# 6x6 example: 32 actuators, numbered row by row
  -1    0    1    2    3   -1
   4    5    6    7    8    9
  10   11   12   13   14   15
  ...
```

BMC's circular kilo-DM layouts (648 actuators on 28x28, 952 on 34x34) can be generated:

```python
import numpy as np
from bmc_dm import ActuatorMap

np.savetxt("actuator_map.txt", ActuatorMap.circular(28).indices, fmt="%4d")
```

Row 0 of the file is row 0 of every surface. How that grid appears on a camera
(flips or rotations) depends on the optics; check it with `letter_f`.

### 4.4 Flats

| File | Contents |
| --- | --- |
| `.npy` | A surface: a `side x side` numpy array of finite values. Values in cells without an actuator are ignored |
| `.txt` | A vector: `num_actuators` numbers in actuator order (BMC's text format), whitespace or newline separated |

A `.npy` file may also hold a vector of `num_actuators` values. Flats are read-only once
loaded. Values above the soft limits are clipped when applied (with a warning). To try a
file that is not in the config, read it with `read_shape(path, dm.actuator_map)` and send
it with `dm.set_surface(...)`.

### 4.5 Shapes (`shapes/`)

Shapes are files in the formats of 4.4, kept in `shapes/` beside the TOML and named by
their file name without the suffix (`shapes/coma_005.npy` is `coma_005`). They are not
listed in the TOML and are read only when asked for, so adding one needs no config change
and a bad file only fails when it is used. Other files (such as a `.json` record of how a
shape was made) are ignored, and two files with the same name and different suffixes are
refused. `config.shape_files()` lists them; `dm.load_shape(name)` reads one as a surface
and `dm.set_shape(name)` applies it. A config without the folder has no shapes.

### 4.6 Last command (`last_command.npy`)

- Written after every command the driver sends, including each step of `flash_edge` and
  `simulate_turbulence`: a vector of `num_actuators` values, after clipping.
- Written to a temporary file first and then renamed, so a crash never leaves a partial
  file. If it cannot be written, the command is still sent and a warning is logged.
- Read by `connect()`. A missing file means "no previous command". An unreadable or
  invalid file (wrong length, NaN, not a numpy file) is ignored with a warning.
- Shared by every TOML in the same folder. Delete it to forget the last shape.
- Git-ignored, so runtime state is never committed.

### 4.7 Building a config in code

`DMConfig` holds a loaded config and can also be built directly:

```python
from pathlib import Path
from bmc_dm import ActuatorMap, BmcDmController, DMConfig

config = DMConfig(
    name="Test DM",
    actuator_map=ActuatorMap.circular(28),
    soft_limits=(0.0, 0.8),
    serial_number="30CW009#052",  # optional
    flats={"inst": my_flat_surface},  # optional, name to surface
    default_flat="inst",  # optional, no automatic default here
    sdk_profiles_path=None,  # optional Path; None is the SDK's install, unchecked
    sdk_maps_path=None,  # optional Path
    sdk_calibrations_path=None,  # optional Path
    pcie_card=None,  # optional, from 1; required with a PCIe profile
    logfile="bmc_dm",  # ".log" is appended when missing
    last_command_path=Path("last_command.npy"),  # optional; None saves nothing
)
dm = BmcDmController(config)
```

A config built this way saves no last command unless `last_command_path` is given, and
checks a profile only when `serial_number` and `sdk_profiles_path` are both given.
`dataclasses.replace` derives a variant of a loaded config, checked again, for example
`replace(DMConfig.load("configs/sight/sight.toml"), last_command_path=None)`.

### 4.8 Several mirrors on one machine

Give each mirror its own config folder and each its own controller:

```python
from bmc_dm import BmcDmController

sight = BmcDmController("configs/sight/sight.toml")
kpic = BmcDmController("configs/kpic/kpic.toml")
sight.connect()
kpic.connect()
```

Each controller points the SDK at its own folder for the profile and map, opens its own
PCIe card, saves its own `last_command.npy` and writes its own log. They can live in one
process or in two. Every PCIe config must name its card (`[sdk] pcie_card`): without
one, the SDK opens the next card by itself, starting from the first in every process, so
a second process would drive the first mirror's card with the second mirror's profile.
The driver also refuses a card whose device node (`/dev/bmc_mdrv<card - 1>`) does not
exist, because the SDK silently ignores a card number above the number of cards, and one
this process cannot read and write, which the SDK would report as "No hardware found".

## 5. Controller reference

```python
from bmc_dm import BmcDmController

dm = BmcDmController(config, log=True)
```

| Argument | Meaning |
| --- | --- |
| `config` | Path to the config's TOML file (string or `Path`), or a `DMConfig` |
| `log` | `True`: log to the console and the config's log file. `False`: print messages instead |

Creating a controller loads and checks the config only; it never touches the SDK.

### 5.1 Attributes

| Attribute | Meaning |
| --- | --- |
| `dm.config` | The loaded `DMConfig`: `name`, `soft_limits`, `serial_number`, `flats` (name to surface), `default_flat`, paths |
| `dm.actuator_map` | The config's `ActuatorMap` (section 7) |
| `dm.flat` | The default flat surface (not applied), or `None` without one |
| `dm.lock` | Reentrant lock held around every SDK call; hold it yourself to group calls (see 5.7) |

### 5.2 Connection

| Method | What it does |
| --- | --- |
| `connect(serial_number=None)` | Opens the mirror (serial from the argument, else the config). Points the SDK at the config folder (or the `[sdk]` folders), selects the PCIe card for a PCIe profile, checks that the mirror's actuator count matches the map, and loads `last_command.npy`. Sends no command |
| `disconnect()` | Closes the mirror. Sends no command, but the SDK zeroes the mirror as it closes. A second call only logs a warning |
| `restore()` | Sends the last command again, typically right after `connect()`. Returns the applied surface |
| `is_connected()` | `True` while connected |
| `with BmcDmController(...) as dm:` | Disconnects on leaving the block, even after an error. `connect()` is still called explicitly inside |

`connect()` raises `DMError` if the SDK module is missing, the DM is already connected,
the SDK reports an error (for example, no profile for that serial), or the actuator
count differs from the map. On a count mismatch, or if the first readback fails, it
closes the mirror it opened, which zeroes that mirror, and the controller can connect
again. After the SDK's `open_dm()` itself fails, nothing is closed (see section 9). It
raises `ValueError` if no serial number is known.

### 5.3 Sending commands

Every method below sends one command (unless noted), saves it as the last command, and
returns the surface that was applied, after clipping. All of them need a connected DM.

| Method | Sends |
| --- | --- |
| `set_vector(vector)` | One value per actuator, in actuator order |
| `set_surface(surface)` | A `side x side` surface; cells without an actuator are ignored |
| `set_flat(name=None)` | A flat from the config, by default the default flat |
| `set_shape(name)` | A shape from `shapes/` (4.5); `load_shape(name)` reads it without sending |
| `zero()` | 0 on every actuator |
| `initialize()` | The default flat, or zeros without one; returns `True` and marks the DM initialized (`is_initialized()`) |
| `poke(pattern, amplitude, *, bias=None, **pattern_args)` | `bias + amplitude x pattern` (see 5.4) |
| `add(pattern, amplitude, **pattern_args)` | `last command + amplitude x pattern` |

Before sending, every command is checked: a wrong shape, non-numeric values, or NaN or
infinite values raise `ValueError` and nothing is sent.

### 5.4 Pokes and patterns

`poke` takes a pattern in either of two forms:

- a pattern function from section 6, plus its arguments as keywords; the driver supplies
  the actuator map: `dm.poke(zernike, 0.2, noll=5)`;
- a ready-made surface: `dm.poke(crosshair(dm.actuator_map, width=4), -0.1)`.

`bias` sets what the pattern is added to:

| `bias` | Base |
| --- | --- |
| `None` (default) | The default flat, or zeros without one |
| a number, e.g. `0` or `0.4` | That value on every actuator (`bias=0` starts from zeros) |
| a surface | That surface |

`amplitude` is in normalized units. Patterns are unit sized: selections are 1 on the
chosen actuators and 0 elsewhere, `sine` runs from -1 to 1, and Zernikes have a
peak-to-valley of 1. So `dm.poke(actuators, -0.1, indices=0)` lowers actuator 0 by 0.1
below the flat.

`add` works like `poke` with the last command as the bias. Right after `connect()` that is
the command loaded from `last_command.npy`.

```python
dm.poke(crosshair, -0.1)  # flat - 0.1 on a centered cross
dm.poke(grid, 0.1, row=0, column=0, spacing=4)
dm.poke(sine, 0.05, frequency=3, angle=0.5)  # 3 cycles across the grid, tilted 0.5 rad
dm.poke(zernike, 0.2, noll=5, bias=0)  # on zeros instead of the flat
dm.add(actuators, 0.02, indices=[100, 101])  # nudge two actuators
```

### 5.5 Reading the shape

| Method | Returns |
| --- | --- |
| `get_vector()` | The last command, one value per actuator |
| `get_surface()` | The last command as a surface |

The last command is the one this session sent last, or right after `connect()` the one
loaded from `last_command.npy` (zeros without one). It is the driver's record of what it
commanded, not a measurement: the SDK has no way to read the mirror's real shape, so
drift can only be seen optically. Right after `connect()` the mirror has usually been
zeroed by the previous session's close; `restore()` puts the shape back. Both methods
raise `DMError` when not connected.

### 5.6 Routines

**`flash_edge(amplitude=-0.2, pause_s=0.3, iterations=20, *, bias=None)`** alternates two
interleaved sets of edge actuators (every third edge actuator, starting at index 0 and at
index 1), holding each for `pause_s`, so the pupil edge blinks on a camera. It blocks for
about `2 x pause_s x iterations` seconds (12 s by default), then sends `bias` (as in
`poke`: the default flat by default). The bias is also restored after Ctrl-C or an
error, and the Ctrl-C or error is then raised as usual.

**`simulate_turbulence(nolls, amplitudes=0.002, rate_hz=5.0, duration_s=10.0, *, bias=None)`**
sends `rate_hz x duration_s` random wavefronts on top of `bias`, each held for
`1 / rate_hz` seconds. Every wavefront is a sum of the Zernikes in `nolls`, each with an
amplitude drawn from a zero-mean Gaussian whose standard deviation is `amplitudes` (one
number for all, or one per Noll index). Ctrl-C stops it early without raising. The bias is
sent again at the end. It returns the wavefronts actually applied, without the bias, as
an array of shape `(steps, side, side)`. Needs poppy.

```python
dm.flash_edge(-0.1, pause_s=0.3, iterations=20)
wavefronts = dm.simulate_turbulence(range(4, 30), amplitudes=0.002, rate_hz=5, duration_s=10)
```

### 5.7 Status, logging and threads

`dm.status_report()` returns a snapshot of what the mirror was sent. It never calls the
SDK, so it is safe from any thread, connected or not.

```python
print(dm.status_report().summary())
# holding: 0.362 to 0.556, 0 at a limit, largest neighbor step 0.136
```

| Field | Meaning |
| --- | --- |
| `mirror_state` | `off` (disconnected: zeroed, HV off), `zeroed` (connected, nothing sent yet, so every actuator is at 0) or `holding` (the last command is on the mirror) |
| `last_command_at` | UTC time of the last command this session, or `None` |
| `minimum`, `maximum` | Range of the last command. While `zeroed`, this is the saved shape `restore()` would send |
| `at_limit` | Actuators at either soft limit |
| `max_neighbor_step` | Largest difference between neighboring actuators |
| `last_message` | The latest log message, as in `get_status()` |

The command statistics are `None` while `off`. `connect()` logs the summary.

- `get_status()` returns `(code, message)` for the latest message: code `-1` after an
  error, `0` otherwise.
- `set_verbose(True)` also logs debug messages, such as `flash_edge` progress.
- Every SDK call runs under `dm.lock`, so several threads may share one controller. Hold
  the lock to make several calls one step, for example reading then sending:

  ```python
  with dm.lock:
      surface = dm.get_surface()
      dm.set_surface(surface * 0.9)
  ```

## 6. Pattern functions

Each function takes the actuator map first and returns a `side x side` surface. Call them
directly as `crosshair(dm.actuator_map)`, or pass them to `poke`/`add` without the map:
`dm.poke(crosshair, -0.1, width=4)`.

| Function | Returns | Errors |
| --- | --- | --- |
| `actuators(map, indices)` | 1 on the actuators with these vector indices (an int or a list, counted from 0) | `TypeError` for non-integers, `ValueError` out of range |
| `grid(map, row, column, spacing)` | 1 on one cell per `spacing x spacing` block, at `(row, column)` within each block | `ValueError` if `row` or `column` is negative or `spacing < 1` |
| `rows(map, indices)` | 1 on whole grid rows (an int or a list) | numpy's `IndexError` out of range |
| `columns(map, indices)` | 1 on whole grid columns | numpy's `IndexError` out of range |
| `crosshair(map, width=2)` | 1 on a centered cross with bars `width` cells wide (on an even grid like Sight's, an even width centers it exactly) | `ValueError` if `width < 1` |
| `letter_f(map)` | 1 on a capital F, scaled to the grid, to check orientation on a camera | |
| `edge(map, start=0, step=1)` | 1 on every `step`-th edge actuator, among edge actuators with index `>= start` | |
| `sine(map, frequency=1.0, angle=0.0, phase=0.0)` | A sinusoid from -1 to 1 with `frequency` cycles across the grid, at `angle` and `phase` in radians | |
| `zernike(map, noll)` | One Zernike by Noll index (1 is piston, 4 focus, 5 and 6 astigmatism) | needs poppy |
| `zernike_basis(map, max_noll)` | Array `(max_noll, side, side)`; `basis[noll - 1]` is one Zernike | `ValueError` if `max_noll < 1`; needs poppy |

Notes:

- *Edge actuators* are those missing a neighbor above, below, left or right (80 on
  Sight). With row-by-row numbering, consecutive edge indices alternate between the left
  and right sides, so use an odd `step` with `edge` to spread the selection around.
- *Zernikes* come from poppy, on a circle that covers the active region. Every term except
  piston is scaled to a peak-to-valley of 1 over the actuators. Bases are cached, so
  repeated calls are fast. Without poppy, they raise `ModuleNotFoundError`; install it
  with `pip install -e ".[zernike]"`.
- Selections and the F may cover cells without actuators; those cells are ignored when
  sent.

## 7. ActuatorMap

`dm.actuator_map` (or `ActuatorMap(...)`, `ActuatorMap.circular(side)`,
`ActuatorMap.from_file(path)`) converts between vectors and surfaces:

| Member | Meaning |
| --- | --- |
| `side`, `shape` | Grid size, and `(side, side)` |
| `num_actuators` | Number of actuators N |
| `indices` | The grid of vector indices, `-1` where there is no actuator |
| `mask` | `True` on cells with an actuator |
| `edge_actuators` | Sorted vector indices of the edge actuators |
| `to_surface(vector)` | Place N values onto the grid (0 elsewhere) |
| `to_vector(surface)` | Read N values off a surface, in actuator order |
| `circular(side)` | BMC's circular layout, numbered row by row (648 at 28, 952 at 34) |
| `from_file(path)` | Read an `actuator_map.txt` |

All arrays are read-only. A grid that is not square or does not number 0 to N-1 exactly
once raises `ValueError`.

```python
amap = dm.actuator_map
print(amap.indices[0])  # vector indices along grid row 0
row, column = np.argwhere(amap.indices == 390)[0]  # where actuator 390 sits
```

## 8. Errors and logging

| Exception | Raised for |
| --- | --- |
| `DMError` | SDK failures (with BMC's own message), commands or reads while not connected, a missing SDK, an actuator count mismatch |
| `ConfigError` | An invalid config: TOML, actuator map, flat, SDK folder or BMC's profile. Subclass of `ValueError`; the message names the file |
| `ValueError` | Bad input: wrong shape, NaN or infinite values, unknown flat, bad routine arguments, no serial number |
| `TypeError` | Non-integer actuator indices |

Controller errors are also logged and set `get_status()`. A command that fails its
checks is not sent.

```python
from bmc_dm import DMError

try:
    dm.set_flat()
except DMError as error:
    print(f"DM failed: {error}")
```

Logging (`log=True`, the default) writes to the console and to the config's log file
(`[log] file`, else `bmc_dm_<TOML name>.log` in the working folder). Messages include connects and
disconnects, clipping warnings, loaded or ignored last commands, and all errors. The SDK
also prints its own `DEBUG - ...` and `WARN - ...` lines to the console; they are normal.

## 9. How the SDK behaves

These are properties of BMC's DM-SDK, confirmed in its source, that shape how the driver
works:

- **Closing zeroes the mirror.** The SDK's `close_dm()` sets every actuator to zero and
  disables the outputs (USB drivers also switch off the high voltage). The SDK does the
  same when its object is destroyed, including when Python exits. A mirror keeps its
  shape only while a controller stays connected; `last_command.npy` and `restore()`
  bring it back in the next session.
- **The mirror cannot be read back.** The SDK only sends values to the hardware. Its
  `get_actuator_data()` returns its own copy of the last command (zeros after opening).
  The driver keeps its own record instead (section 5.5).
- **SDK calls on a closed mirror crash Python** (segmentation fault). The driver checks
  the connection before every call, so this cannot happen through the driver; do not
  call the `bmc` module directly on a closed mirror.
- **A failed PCIe open can leave the card open and must not be closed.** Three early
  failures in `BMC_PCIeOpenDM` (the hardware revision read, the design ID check and the
  mode register write) return with the card's device node still open and before the SDK
  sets up its private state. `close_dm()` would then dereference that missing state and
  crash, so the driver never calls it after a failed `open_dm()`. The device node stays
  open until the process exits.
- **Serial numbers are exactly 11 characters**, e.g. `30CW009#052`. Others fail with
  "An invalid serial number was entered."
- **A missing profile** fails with "Error opening file." The SDK looks for
  `<serial>.dm` in its profiles folder, which the driver sets to the config's folder;
  loading the config already refuses a missing profile.
- **Folders that do not exist are replaced** by the SDK's install folders under `/opt`,
  without a message. The driver refuses them when the config loads.
- **PCIe cards are picked by number.** `set_device_id()` before `open_dm()` selects one;
  without it, or with a number above the card count, the SDK takes the next card itself
  (section 4.8).
- **A card the process cannot open looks absent.** The SDK counts cards by opening their
  device nodes, so missing permissions end in "No PCIe DM devices were found" and "No
  hardware found". Group membership applies to processes started after it was granted:
  a tmux server that was already running keeps its old groups.
- **Two numberings of the driver mode.** The profile's `hva` follows the SDK's numbering
  (0 Camera Link, 1 S-driver, 2 KILO1024, 3 KILO2K, 4 KILO4K), which is what `open_dm`
  writes to the card. BMC's `bmc_ltest -i` labels the card's mode from an older table, so
  it shows mode 2 as `SD1024 ... Fiber S-Driver`.

## 10. The Sight config

`configs/sight/` describes the Sight testbed's mirror. Use it as the quick start's config:
`BmcDmController("configs/sight/sight.toml")`.

| | |
| --- | --- |
| Mirror | BMC kilo-DM, serial `30CW009#052` |
| Profile | `30CW009#052.dm`: PCIe, KILO driver over fiber, `maxv=295`, `vlim=248` (a command of 1 is 248 V), map `KILO648.map`, no calibration |
| PCIe card | 1 |
| Verified on hardware | 2026-11-30, SDK 4.1.3, Ubuntu 26.04, kernel `7.0.0-38-realtime`: connect on card 1, map load (1024 channels), 648 actuators, zero and disconnect, three times. No actuator motion tested yet |
| Grid | 28 x 28, 648 actuators in a circle, numbered row by row (`ActuatorMap.circular(28)`), 80 edge actuators |
| Soft limits | 0.0 to 0.98, that is up to 243 V of the 248 V `vlim` |
| Default flat | `inst` |

BMC's profile and map, and every flat in `flats/`, came from the mirror's previous
Windows control computer (2026-11-30). The flats keep the names the optical team gave
them; `sight.toml` gives each a short name for `set_flat()`.

| Name | File in `flats/` | Range |
| --- | --- | --- |
| `inst` | `Sight_INST_flat.npy` | 0.362 to 0.556 |
| `quick` | `SightDM_2024Oct4_QuickFlat.npy` | up to 0.798 |
| `mean250`, `mean400`, `mean500`, `mean600`, `mean700` | `SightDM_2024Oct7_Mean250.npy` and so on | means 0.25 to 0.70, peaks up to 0.900 |
| `bmc_basic` | `30CW009#052_FLAT_MAP_COMMANDS.txt` | BMC's factory flat, 0.562 to 0.975 |
| not listed | `flat_inst.txt`, `flat_500.txt` | `Sight_INST_flat` and `Mean500`, transposed |

Every listed flat fits under the 0.98 maximum, BMC's factory flat included, so none is
clipped when applied. `bmc_basic` is the old control code's name for BMC's flat; that code
capped commands at 0.8, so on the old setup it was never applied whole. `flat_inst.txt` and
`flat_500.txt` hold the same values as `Sight_INST_flat.npy` and
`SightDM_2024Oct7_Mean500.npy` in transposed order: loaded as vectors, they would reach
the mirror flipped across its diagonal. The old control code sent the `.npy` flats row by
row, as this driver does, and they agree better with BMC's factory flat that way; the
mirror's orientation test (`letter_f` on the camera) settles it.

`shapes/` is empty for now. Shapes saved during calibrations on SIGHT are added there, each
with a `.json` record of how it was made, once they are worth keeping.

Actuator indices are counted from 0, as in the lab's original code. Patterns match that
code exactly, except `letter_f`, which is centered on the grid.

`bringup.toml` beside it is the config for bringing the mirror up on SIGHT: the same
profile, map and flats, a 0.4 soft maximum and no default flat.

## 11. Trying it without a mirror

The SDK has a dummy driver for software testing: a profile with `type=2` opens without
hardware, needs no map or card, and accepts every command. Use it under a made-up serial
and a separate profiles folder, so it can never be mistaken for the real mirror's
profile:

```python
from dataclasses import replace
from pathlib import Path

from bmc_dm import BmcDmController, DMConfig, zernike

profiles = Path("dummy_profiles")
profiles.mkdir(exist_ok=True)
lines = ["type=2", "hva=0", "size=648", "maxv=300", "vlim=150", "map=", "inactive=0"]
# BMC profiles are text with every byte XOR-ed with 0x83
(profiles / "DUMMY000648.dm").write_bytes(
    b"\n".join(bytes(b ^ 0x83 for b in line.encode()) for line in lines) + b"\n"
)

config = replace(
    DMConfig.load("configs/sight/sight.toml"),
    serial_number="DUMMY000648",
    sdk_profiles_path=profiles.resolve(),
    last_command_path=None,  # keep the dry run out of the folder's last_command.npy
)
with BmcDmController(config) as dm:
    dm.connect()
    dm.set_flat()
    dm.poke(zernike, 0.1, noll=5)
```

Set `size` to your mirror's actuator count. Every driver feature runs this way; only the
SDK's own readback (`get_actuator_data()`) stays at zero.

## 12. Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `DMError: BMC DM-SDK Python module (bmc) is not installed` | `import bmc` failed. Run `python -c "import bmc"` to see why, then use the rows below |
| `No module named 'bmc'` | The venv cannot see the SDK. Add the `.pth` file (section 2.2), or install the SDK (2.1) |
| `libBMC.so.4: cannot open shared object file` | The SDK's libraries are not registered. Rerun `sudo ./install.sh`, or set `LD_LIBRARY_PATH="/opt/Boston Micromachines/lib"` |
| `import bmc` crashes or reports an undefined symbol | Most likely the venv's Python differs from the one the SDK was built for. Create the venv with the system `python3` |
| `ConfigError: ... <serial>.dm: No such file` | No `<serial>.dm` in the config folder. Copy BMC's profile there, keeping its name |
| `ConfigError: Profile ...: ...` | BMC's profile does not fit the config (section 1.3 lists the checks). Use the right profile or actuator map |
| `ConfigError: SDK folder ... does not exist` | An `[sdk]` folder is wrong. Fix it, or leave it out to use the config folder |
| `DMError: PCIe card N ... does not exist` | `[sdk] pcie_card` names a card the machine does not have. Check `ls /dev/bmc_mdrv*` (card 1 is `bmc_mdrv0`) |
| `DMError: Cannot open PCIe card N ...` | The process is not in the device's group. Check `id -nG` against `ls -l /dev/bmc_mdrv0`; log in again after being added, and start a new tmux server (`tmux -L <name>`) instead of a session in one that was already running |
| `Failed to open DM ...: Error opening file.` | The SDK did not find a file the profile names, or the serial passed to `connect()` has no profile in the folder |
| `Failed to open DM ...: An invalid serial number was entered.` | The serial is not 11 characters. Check `[dm] serial_number` or the `connect()` argument |
| `DM ... has N actuators, the ... actuator map has M` | The config does not match the mirror (or the profile). Use the right config |
| Opening a USB DM fails with a permissions or access error | udev rules not applied. Unplug and replug the driver after installing |
| `ModuleNotFoundError: No module named 'poppy'` | Zernikes and turbulence need poppy: `pip install -e ".[zernike]"` |
| `Clipped N of 648 values to [0.0, 0.8]` | The command went past the soft limits; the clipped command was sent. Lower the amplitude or bias |
| `Ignoring saved command ...` | `last_command.npy` was invalid and was ignored; the next command overwrites it |
| The mirror is at zero after `connect()` | Expected: the SDK zeroed it when the last session closed. Call `restore()` |
| SDK build fails at the SWIG or Python step | The source folder path contains a space. Move it to a path without spaces |
| PCIe `modprobe` fails: "Key was rejected by service" | Secure Boot blocks the module. Disable Secure Boot or sign the module |

## 13. Development

The tests replace the SDK with a fake `bmc` module, so they run on any machine without
the SDK or a mirror:

```bash
pip install -e ".[dev,zernike]"
pytest && mypy bmc_dm.py test_bmc_dm.py && pylint bmc_dm.py test_bmc_dm.py \
  && ruff check . && ruff format --check .
```

The whole driver is one file, `bmc_dm.py`; the tests are in `test_bmc_dm.py`.
