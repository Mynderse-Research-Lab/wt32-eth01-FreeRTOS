# Getting started

*[README](/README.md) › Getting started*

**Read this when** you set up a PC for this project for the first time. Follow
the steps in order; each ends with what "done" looks like. Then go on to the
[reading path](/README.md#read-next).

The steps are for Windows 10 or 11, which the team uses. CI builds the same code
on Ubuntu (`.github/workflows/firmware-ci.yml`), so the commands also work on
Linux with that workflow's packages.

## 1. Ask for access

Ask the project lead for:

-   push access to the GitHub repositories (this one is public, so cloning needs
    none);
-   the supervisor toolbox password and the Raspberry Pi password;
-   a free static address on the cell switch (step 6).

Keep the passwords out of docs, scripts and commits. The tools read them from
user environment variables:

```powershell
[Environment]::SetEnvironmentVariable("ADSB_DEV_PASS", "<toolbox password>", "User")
[Environment]::SetEnvironmentVariable("PI_PASS", "<Pi password>", "User")
```

Open a new terminal afterwards so it sees them.

## 2. Install the tools

| Tool | Version | Install | Used for |
|------|---------|---------|----------|
| Git | any recent | [git-scm.com][git] | Source control |
| ESP-IDF | v6.0, the version CI pins | The ESP-IDF Installation Manager (EIM), below | Firmware build and flashing |
| Python | 3.10 or later | [python.org][python], with the `py` launcher | `tools/` scripts; ESP-IDF's minimum too |
| GCC (MinGW-w64), CMake 3.16 or later, Ninja | any recent | `scoop install gcc cmake ninja` ([Scoop][scoop]), or any MinGW-w64 GCC | Host unit tests |

**ESP-IDF.** Espressif recommends EIM for v6.0 and newer
([Windows setup][idf-win], "Installation of ESP-IDF and Tools on Windows"):

```powershell
winget install Espressif.EIM-CLI
eim install -i v6.0
```

The default base folder is `C:\esp` ([EIM expert installation][eim-path]). EIM
also offers a GUI (`winget install Espressif.EIM`) and checks Git and Python for
you.

**Python packages.** Only three scripts need packages outside the standard
library:

-   `tools/test_serial_console.py`: `py -3 -m pip install pyserial`
-   `tools/simulate_vision_output.py`, for its plot: `py -3 -m pip install
    matplotlib`
-   `tools/switch_traffic_logger.py`: Scapy and Npcap, as in
    [tools/README.md](/tools/README.md)

**Done when** `git --version`, `py -3 --version`, `gcc --version`,
`cmake --version` and `ninja --version` all answer in a new terminal, and EIM
lists v6.0.

## 3. Get the code

```powershell
git clone -o upstream https://github.com/Mynderse-Research-Lab/wt32-eth01-FreeRTOS.git
cd wt32-eth01-FreeRTOS
```

The team calls the GitHub remote `upstream`; the docs and scripts assume that
name. Branch and commit rules are in [CONTRIBUTING.md](/CONTRIBUTING.md).

**Done when** `git remote -v` shows `upstream`.

## 4. Run the host tests

The host tests need no ESP-IDF. The first configure downloads Unity v2.6.0, so
it needs internet access (`test/host/CMakeLists.txt`).

```powershell
cmake -S test/host -B build/host -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

Name the compiler and generator on the first configure. Otherwise CMake may pick
Visual Studio's compiler or NMake and fail. `-G "MinGW Makefiles"` works too.

**Done when** `ctest` ends with `100% tests passed`.

## 5. Build the firmware

Open a terminal with the ESP-IDF environment active
([Start a project on Windows][idf-start], "Activate the Environment"): the
desktop shortcut EIM creates (named like `IDF_v6.0_Powershell`), or **Open IDF
Terminal** from the EIM GUI's dashboard. In that terminal, from the repository
root:

```powershell
idf.py -C idf build
```

The target, `esp32`, comes from `idf/sdkconfig.defaults`. The first build
downloads the `espressif/lan87xx` component
(`lib/EthernetLink/idf_component.yml`) into `idf/managed_components/`, so it
needs internet access too. The image is `idf/build/wt32_eth01_gantry.bin`.

Two warnings are expected:

-   A reminder from `include/axis_drivetrain_params.h` that the gantry geometry
    offsets are still development-rig placeholders. CI hides it with
    `CONFIG_GANTRY_SUPPRESS_GEOMETRY_WARNING` (`idf/main/Kconfig.projbuild`);
    local builds keep it visible.
-   The deprecated `intr_type` in `UiManager.cpp` (D7 in the
    [SpiDisplay reference](/lib/SpiDisplay/REFERENCE.md#known-issues)).

If the build fails instead:

-   **The environment fails to activate, or the wrong Python runs:** a
    PowerShell `python` alias can hide the ESP-IDF Python. Run
    `Remove-Item alias:python` in that terminal, then retry.
-   **`idf.py` asks for `fullclean`:** the build folder was configured from a
    different ESP-IDF Python environment. Run `idf.py -C idf fullclean`, or
    build into another folder with `-B`. Seen on the team PC on 2026-11-13,
    where two ESP-IDF installs exist.

**Done when** the build ends with `Project build complete` and only the two
warnings above.

## 6. Reach the cell

The controller, the supervisor (a Raspberry Pi) and the other nodes share an
unmanaged cell switch on `10.42.0.0/24`
([cell topology][topology]).

1.  Plug the PC into the cell switch.
2.  Give that adapter the static address from step 1, outside the Pi's DHCP
    range of `10.42.0.50` to `.80`, with mask `255.255.255.0`.
3.  Open the supervisor toolbox at `http://10.42.0.1/dev` and log in with the
    toolbox password. Its log view shows the gantry's live log.
4.  Optional: the gantry console directly, `ncat 10.42.0.100 2323`
    ([Gantry firmware §5](/GANTRY_FIRMWARE.md#5-console-contract)).

**Done when** the toolbox console answers `status` from the gantry.

## 7. Flash the gantry

Read the [working rules](KNOWLEDGE_TRANSFER.md#machine-safety-and-working-rules)
first. Two matter for every flash: send `stop` then `status` beforehand, and
keep the space under Z clear, because Z has no brake.

**Over the cell switch** (the usual way), from the repository root:

```powershell
py -3 tools/supervisor_ota.py idf/build/wt32_eth01_gantry.bin --host 10.42.0.1
```

The script sends `stop` and `status` itself and refuses to flash while the
motors are enabled, the gantry is busy or parameters are unsaved. It reads
`ADSB_DEV_PASS`. Pass `--host`: the script's default is not a cell address.
Other routes and the rollback are in the
[GantryOta reference](/lib/GantryOta/REFERENCE.md#partitions-and-flashing).

**Over a serial cable** (a blank board, or when Ethernet is down):

1.  Wire a USB–TTL adapter and enter programming mode as in
    [Entering programming mode](EXPECTED_ELECTROMECHANICAL_ASSEMBLY.md#entering-programming-mode).
2.  Find its COM port in Device Manager: unplug and replug the adapter and see
    which port comes back. If none appears, install the driver for the adapter's
    USB–UART chip ([serial connection][idf-serial], "Check Port on Windows").
3.  In the ESP-IDF terminal: `idf.py -C idf -p COM3 flash monitor`, with your
    port. `Ctrl+]` leaves the monitor.

**Done when** the toolbox `ota` command shows your build's version under
`App Project`.

## 8. Before your first change

1.  Read the [knowledge transfer](KNOWLEDGE_TRANSFER.md), sections 1 to 4.
2.  Read [CONTRIBUTING.md](/CONTRIBUTING.md): the gate every commit must pass,
    and the documentation rules.
3.  Check [Blockers and decisions](OPEN_ITEMS.md#blockers-and-decisions) and the
    open items for your subsystem.

## See also

-   **Next:** [Knowledge transfer](KNOWLEDGE_TRANSFER.md), the first step of the
    reading path.
-   **Up:** [README](/README.md).
-   **Also:** [CONTRIBUTING.md](/CONTRIBUTING.md) for the everyday commands,
    [tools/README.md](/tools/README.md) for the helper scripts.

[git]: https://git-scm.com/install/windows
[python]: https://www.python.org/downloads/windows/
[scoop]: https://scoop.sh/
[idf-win]: https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32/get-started/windows-setup.html
[eim-path]: https://docs.espressif.com/projects/idf-im-ui/en/latest/expert_installation.html
[idf-start]: https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32/get-started/windows-start-project.html
[idf-serial]: https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32/get-started/establish-serial-connection.html
[topology]: EXPECTED_ELECTROMECHANICAL_ASSEMBLY.md#3-networks-and-cell-topology
