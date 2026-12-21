# BlastEm for XBAND

XBAND was the online service for the Sega Genesis (1994–1997): a modem cartridge
that sat between the console and the game and let you play against people far
away. This is a version of the [BlastEm](https://www.retrodev.com/blastem/)
emulator that can run the ROM of your own XBAND cartridge and connects two
players over the internet.

> **You need the ROM of your own XBAND cartridge (version 1.0).** It is not
> included and can't be downloaded here.
> [How to make the dump](#1-dump-your-xband-cartridge)

Windows is the tested platform, the macOS build is experimental. The
ready-to-run package is under [Releases](../../releases).

## What you need

- a Windows PC (or a Mac)
- your own XBAND cartridge for the Genesis, ROM version 1.0, to make the dump
- a way to read it, for example an Everdrive MD (or a clone) with
  [xband_sak](https://github.com/g0-07/xband_sak)
- ROMs of the games you want to play. One game is included: Gipfelsturm.

## 1. Dump your XBAND cartridge

With [xband_sak](https://github.com/g0-07/xband_sak), the Swiss Army Knife for
XBAND. You need to do this only once, and it does not change the cartridge.

1. Download xband_sak from its
   [releases](https://github.com/g0-07/xband_sak/releases), unpack it and copy
   the program to the SD card of your Everdrive.
2. Plug the Everdrive into the XBAND cartridge like a game, and the XBAND
   into the console. Leave the XBAND switched off for now.
3. Turn on the console and start xband_sak from the Everdrive menu.
4. When it says *"Flip the XBAND switch and press any button!"*, do that.
5. Choose **(flash)rom manager**, then **backup ROM to SD**. Pick a folder and
   enter a file name. Wait for *"done!"*.
   Do **not** choose *flash ROM from SD*: that is for modified cartridges.
6. Turn off the console and copy the `.rom` file from the SD card to your PC.

It has to be ROM version 1.0:

| | |
|---|---|
| Size | 524,288 bytes |
| SHA-1 | `1c36068a61253fead129e0299db110b7a6a37cdf` |

To check it on Windows: `certutil -hashfile yourdump.rom SHA1`. Dumps made with a
chip programmer often have the two bytes of every word swapped; the launcher
accepts those, too, but the SHA-1 is a different one then.

There is no download for this file here. Please don't ask for it, and don't
share yours.

## 2. Install and start

1. Download `XBAND-Beta.zip` from [Releases](../../releases) and unpack it into
   a folder you can write to, for example `Documents\XBAND`. Don't use
   `Program Files`.
2. Put your XBAND dump into the `roms` folder.
3. Put your game ROMs there as well. File names don't matter. `.bin`, `.md`,
   `.gen`, `.smd`, `.rom` and `.zip` work, and the launcher shows what it found.
4. Start `blastem.exe`, choose a game and press **Play**.
   - Windows may warn about an unknown program. Click *More info* and then
     *Run anyway*.
   - If the firewall asks, allow access for private and public networks.
5. The first time, the XBAND asks for a **code name**. That is your player
   name. The first connection takes about half a minute, because the box loads
   its updates.
   *"This game may not be available on XBAND yet"* is normal on a new box: it
   gets the list of games when it connects for the first time.

The modem driver in the ROM wants a phone line. While loading, the emulator
replaces it with a driver for a serial line
([xband_fredserial](https://github.com/g0-07/xband_fredserial)). Your file stays
as it is.

## Supported games

| Game | Notes |
|---|---|
| Gipfelsturm | A card game for 2 to 4 players, made for the Genesis. **Included** in the package. Online: the two of you plus up to two computer players, 60 seconds per turn. |
| Mortal Kombat | |
| Mortal Kombat II | |
| Super Street Fighter II | |
| NBA Jam | Two revisions exist and they can't play each other. The launcher shows which one you have. |
| Madden NFL '95 | |
| NHL '95 | |
| Sensible Soccer International Edition | European version. Online it starts with the team selection: each player picks one team. The pitch is random, and there is no pause. |
| Road Rash 3 | Known to be buggy online, and it reports no results. |

Unless noted otherwise: US versions. Their ROMs are not included and can't be
provided.

## Playing

- To find an opponent, go to **Main menu → Challenge → Yes**. The box connects
  to the server by itself and looks for someone with the **same game**: one
  player waits, the other joins.
- **Mailbox** has mail to other players and the news, **Stats** your points.
- **Two players on one PC:** start `blastem.exe` twice and tick *"This is the
  second player on this PC"* in the second one. Only the first one has sound.

| | |
|---|---|
| Gamepad | Works as soon as it is plugged in |
| Direction | Arrow keys |
| A B C | A S D |
| X Y Z | Q W E |
| Start | Enter |
| Full screen | F11 |
| Screenshot | P |
| Menu | Esc. **Not during a match**: it stops the game for both players. |

You can change these in the launcher under **Controls**.

## Connection

- The game runs **directly between you and your opponent**, and you don't need
  to open any ports. Only if your routers don't allow that, as some mobile and
  company networks do, it goes through the server in Germany.
- The two consoles run in lockstep, frame by frame. The further apart you are,
  the later the game reacts to your buttons: hardly noticeable within a country,
  about a tenth of a second between Europe and North America. Up to a ping of
  roughly 150 ms the game should run at full speed.
- A cable is better than Wi-Fi.

## Something went wrong?

1. Close the game.
2. Run `collect-logs.bat`. It creates `xband-report.zip`.
3. Open an [issue](../../issues) and attach the zip. Include the time, the game
   and what happened.

Please do this **before you start the next game**, because the next game
overwrites the logs. The report has your code name, the server address and your
opponent's internet address. It has no passwords.

## Building from source

The XBAND parts are in `xband*.c`, the launcher is in
`nuklear_ui/blastem_nuklear.c`.

- **Windows**, cross-compiled with MinGW, for example in a Debian container
  with `gcc-mingw-w64-x86-64-win32`:
  `make PORTABLE=1 OS=Windows CPU=x86_64 WINDOWED=1 blastem.exe`
- **macOS**: see `.github/workflows/macos.yml`. BlastEm translates 68000 code to
  x86-64 at run time, so it is built for Intel; on Apple Silicon it runs through
  Rosetta 2.

The release package adds `xband-bridge`, a separate program for the network
connection, the driver patch and Gipfelsturm. They are not part of this
repository.

## License

Released under the GNU General Public License v3 (see `COPYING`), like BlastEm
itself.

- [BlastEm](https://www.retrodev.com/blastem/) is copyright Michael Pavone and
  contributors. This is a modified version, changed in 2026 by g0-07.
  It is based on the [libretro mirror](https://github.com/libretro/blastem),
  whose history is kept here. The original readme is in `README`.
- SDL2 (zlib license, see `sdl/LICENSE.txt`) and GLEW (see `glew/LICENSE.txt`)
  are included for the Windows build.
- Gipfelsturm in the release package is a game of its own and comes with its
  author's permission.

Unofficial hobby project. Not affiliated with or endorsed by Catapult Entertainment.
XBAND is a trademark of its respective owner. No XBAND firmware or other Catapult code is included.
All other names and trademarks belong to their owners.
