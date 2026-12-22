# XBAND Beta

XBAND was the online service for the Sega Genesis (1994–1997): a modem cartridge
that sat between the console and the game and let you play against people far
away. This project brings it back on the PC. It consists of an emulator with a
virtual XBAND cartridge and a new XBAND server.

**Status: public beta.** Windows is the tested platform; a macOS build is
being tried out. This repository holds the source of the emulator; the
ready-to-run package is under [Releases](../../releases).

https://github.com/user-attachments/assets/c7ce54ad-91ec-48ce-badf-f74c89bfa597

*Two linked boxes: XBAND matchmaking, then a Mortal Kombat II match at full speed.*

---

## What's in it

- **BlastEm with XBAND.** A version of the BlastEm emulator that includes
  the XBAND cartridge and a launcher for picking a game.
- **xband-bridge.** The network link. It starts by itself in the background.
- **XBAND OS.** The firmware of the XBAND box: menus, matchmaking, X-Mail,
  news, stats and player list.
- **Server.** Matchmaking, game patches, X-Mail, news and rankings. It is
  already set up (`xband.cfg`), and you don't need to run one yourself.

**Supported games:**

| Game | Notes |
|---|---|
| Gipfelsturm | A card game for 2 to 4 players, made for the Genesis and for XBAND. **Included** in the package. Online: the two of you plus up to two computer players, 60 seconds per turn. |
| Mortal Kombat | |
| Mortal Kombat II | |
| Super Street Fighter II | |
| NBA Jam | Two revisions exist and they can't play each other. The launcher shows which one you have. |
| Madden NFL '95 | |
| NHL '95 | |
| Sensible Soccer International Edition | European version. Online it starts with the team selection: each player picks one team. The pitch is random, and there is no pause. |
| Road Rash 3 | Known to be buggy online. Its original game patch reports no results. |

Unless noted otherwise: US versions. **Their ROMs are not included and can't be provided.** You need your own.

## Download and first start

1. Download `XBAND-Beta.zip` from [Releases](../../releases).
2. Unpack it into a folder you can write to, for example `Documents\XBAND`.
   Don't use `Program Files`.
3. Put your own game ROMs into the `roms` folder. File names don't matter.
   `.bin`, `.md`, `.gen`, `.smd` and `.zip` all work, and the launcher shows
   which games it found.
4. Start `blastem.exe`, choose a game and press **Play**.
   - Windows may warn about an unknown program. Click *More info* and then
     *Run anyway*.
   - If the firewall asks, allow access for both private and public networks.
5. The first time, XBAND asks for a **code name**. That is your player name.

## Playing

- To find an opponent, go to **Main menu → Challenge → Yes**. The box
  connects to the server by itself and looks for someone with the **same
  game**: one player waits, the other joins.
- **Mailbox** has X-Mail to other players and the XBAND News.
- **Stats** shows your XBAND points. Every finished match counts.
- **Two players on one PC:** start `blastem.exe` twice and tick *"This is the
  second player on this PC"* in the second one. Only the first one has sound.

## Controls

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

- The game runs **directly between you and your opponent**, and you don't
  need to open any ports. Only if both routers block that, as some mobile and
  company networks do, does it go through the XBAND server in Germany.
- The two consoles run in lockstep, frame by frame. The further apart you are,
  the later the game reacts to your buttons. Within a country you'll hardly
  notice it; between Europe and North America it's about a tenth of a second.
  Up to a ping of roughly 150 ms the game should run at full speed, and above
  that it slows down.
- A cable is better than Wi-Fi.

## Something went wrong?

1. Close the game.
2. Run `collect-logs.bat`. It creates `xband-report.zip`.
3. Open an [issue](../../issues) and attach the zip. Include the time, the
   game and what happened.

Please do this **before you start the next game**, because the next game
overwrites the logs. The report has your code name, the server address and
your opponent's internet address. It has no passwords.

## License and credits

- **BlastEm** is free software by Michael Pavone and contributors, licensed
  under GPL v3 (see `COPYING`). The XBAND additions in this repository use
  the same license. The upstream README of BlastEm is in `README`.
- **XBAND** was a product of Catapult Entertainment, Inc. This is a
  non-commercial fan project with no connection to Catapult, Sega or the game
  publishers. All trademarks belong to their owners.
- ROMs of commercial games are not part of this project and are never distributed here.
  Gipfelsturm comes with the package with its author's permission.

## Building from source

The XBAND parts are in `xband*.c`, the launcher in `nuklear_ui/blastem_nuklear.c`.
The network link `xband-bridge` and the XBAND firmware are not part of this
repository; take them from the release package.

- **Windows** (cross-compiled with MinGW, for example in a Debian/Ubuntu
  container with `gcc-mingw-w64-x86-64-win32`):
  `make PORTABLE=1 OS=Windows CPU=x86_64 WINDOWED=1 blastem.exe`
- **macOS** (Homebrew `sdl2`, `glew`, `pkg-config`): `make OS=Darwin blastem`.
  BlastEm translates 68000 code to x86-64 at run time, so it is built for
  Intel; on Apple Silicon it runs through Rosetta 2. The workflow in
  `.github/workflows/macos.yml` builds it on GitHub.
