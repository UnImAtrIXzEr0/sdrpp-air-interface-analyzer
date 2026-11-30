# Contributing

The SDR++ Air Interface Analyzer is maintained by Dennis, DB2OE, as a tool for
our own needs (see the [readme](readme.md): no community project, no
support). Contributions are welcome, but there is no promise that they are
taken over, answered or released.

## Built on the work of others

This program would not exist without the people who built what it stands on.
Our thanks go to:

- **SDR++** by Alexandre Rouma (ON5RYZ) and the SDR++ contributors: the
  receiver, the user interface and the module system (GPL-3.0).
- **SDR++Brown** by sannysanoff and contributors: the code base of this
  edition (v1.2.1, GPL-3.0).
- **sdrpp-tetra-demodulator** by cropinghigh: the TETRA demodulator plugin we
  started from (GPL-3.0).
- **osmo-tetra** by Harald Welte, Sylvain Munaut, Holger Hans Peter Freyther
  and the Osmocom contributors: the TETRA MAC decoder (AGPL-3.0).
- **ETSI**: the TETRA standards the measurements follow and the reference
  code of the speech codec (EN 300 395-2), which the build downloads from
  etsi.org.
- The libraries Dear ImGui, GLFW, FFTW, nlohmann/json, Portable File Dialogs,
  VOLK, libcorrect and zstd, and the hardware donors and patrons of SDR++
  listed in the program (Info / credits).
- Map data: OpenStreetMap contributors, BKG (TopPlusOpen), basemap.de and EOX
  (Sentinel-2 cloudless); callsigns from RadioID.net.

Details on origin, authors and licences: [NOTICE.md](NOTICE.md). Please report
problems with this edition here, not to the authors above.

## How the program is made

The program is developed with the help of an AI assistant (Claude by
Anthropic). The maintainer decides every change, checks the measurements
against the ETSI standards and tests the program on real hardware before a
release. Contributions written with the help of AI are therefore welcome as
well – please say so in the issue or pull request, and test what you submit.

## Issues

- **Bugs:** [open an issue](https://github.com/UnImAtrIXzEr0/sdrpp-air-interface-analyzer/issues/new/choose)
  with version, operating system, SDR and sample rate, and what you did.
- **Ideas and questions:** [Discussions](https://github.com/UnImAtrIXzEr0/sdrpp-air-interface-analyzer/discussions).
- A measured value that does not match the standard: name the standard, the
  version and the clause (for example TS 100 392-2 V3.10.1, 6.6.2).

## Pull requests

- Please open an issue first, so that we can agree on the change before you
  work on it.
- One topic per pull request; describe what changes and how you tested it.
- Measurements follow the ETSI standards strictly; name the clause in the code
  comment.
- The licences stay as they are (GPL-3.0, AGPL-3.0 for the osmo-tetra parts,
  see [NOTICE.md](NOTICE.md)). Do not add code you may not publish under them.

## Privacy

Do not put data of real networks or other people into issues, pull requests,
test data or screenshots: no ISSIs, talkgroups, names, positions, serial
numbers or recordings of networks other than your own or an amateur radio
cell. The tests and pictures of this repository use a synthetic cell
(MCC 901, MNC 9999).

## Band plans and colour maps (JSON)

Band plans and waterfall colour maps are JSON files. JSON files cannot contain
comments; they are only in the examples below for clarity.

### Band plan

```json
{
    "name": "Short name (has to fit in the menu)",
    "country_name": "Name of country or area, if applicable (Use '--' otherwise)",
    "country_code": "Two letter country code, if applicable (Use '--' otherwise)",
    "author_name": "Name of the original/main creator of the JSON file",
    "author_url": "URL the author wishes to be associated with the file",
    "bands": [
        // sorted by their starting frequency
        {
            "name": "Name of the band",
            "type": "Type name ('amateur', 'broadcast', 'marine', 'military', or any type declared in config.json)",
            "start": 148500, // in Hz, integer
            "end": 283500    // in Hz, integer
        }
    ]
}
```

### Colour map

```json
{
    "name": "Short name (has to fit in the menu)",
    "author": "Name of the original/main creator of the colour map",
    "map": [
        // colours as strings "#RRGGBB", from weak to strong
        "#000020",
        "#000091",
        "#1E90FF",
        "#FFFFFF",
        "#FFFF00",
        "#FF0000",
        "#4A0000"
    ]
}
```
