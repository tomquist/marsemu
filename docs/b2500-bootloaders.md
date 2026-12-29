# B2500 bootloaders

What the bootloaders in the published B2500 images do, how they differ, and what that means for
an update. How to run one in marsemu is in
[devices](devices.md#firmware-updates-over-bluetooth).

This was read from the unmodified images and, unless marked *(code only)*, seen when they ran in marsemu. Nothing here was
measured on a device. Times and the effects of a power cut come from the emulator's flash model, which uses
typical values.

## Which image has which

| Bootloader | Images | Its code | Application at | Room for it |
|---|---|---|---|---|
| none of these | HMB V121–V128 | – | 0x08000000 | – |
| old (no number) | HMB V131–V144; HMA V119–V220, V221.2–V221.7, V241–V255; HMJ V100 | 2.3 KB | 0x08002800 | 110 KB |
| 107 | HMA V224–V230, HMJ V104–V116 | 14.7 KB | 0x08007800 | 180 KB |
| 107, a variant | HMA V222.1 | not examined | 0x08007800 | not examined |
| 108 | HMA V232, HMJ-2 V118 | 15.5 KB | 0x08007800 | 180 KB |

Two images change the bootloader and hold no application:

* **HMA V221.1** (HMJ V101 is the same file) goes in as an update for the old bootloader and puts
  107 in its place.
* **HMA V223.1** is built the same way, but is **not usable**: the place its program copies the new bootloader from
  (0xF000) is empty. In marsemu the device accepts it, erases its bootloader and does not start again.
  Its last block has one byte, and the running application (seen with V220.12) does not confirm it. A sender that gives up
  there leaves the device on its old firmware; one that goes on, or fills the block up, does not.
  Which of them the official app does is not known; marsemu goes on.

No bootloader replaces itself. An update over Bluetooth writes the application only, so a device with
107 that gets HMA V232 keeps 107, although the file contains 108. `uboot_version` in the device's description
tells which one it has; a device without that field has the old one.

## Old and new

| | Old | 107 and 108 |
|---|---|---|
| Who receives the image | the running application, over Bluetooth | the bootloader itself, over Bluetooth |
| Where it goes | to 0x0801E000; the bootloader copies it after a restart | straight over the old application |
| Without an application | about 4 s, for the copy | from the restart to the end of the transfer, about a minute |
| Transfer broken off | the old application goes on | the bootloader waits for a new transfer, without limit |
| Power cut during the transfer | the old application starts | the bootloader starts and waits for a new transfer |
| Power cut during the copy | the copy starts again | – |

So the old one always has a complete application in the flash, and the new ones are always there to take
another. Once a new one has accepted `3A`, it does not go back to the old application,
even if nothing has been written yet.

**Checks.** All of them compare the size and the byte sum of the image, during an update only: the old one
after its copy (the application did it before, too), the new ones after the transfer. They look at no signature, model or version, and at a normal
start only at whether the application's first word can be a stack pointer.

**Start of the old one.** A state word at 0x08002010 decides: 3 starts the application, 2 copies the update.
With any other value it waits for ever.

**Start of the new ones.** The state at 0x0803B810 and a flag at 0x0803B827 decide:

| State | Flag | |
|---|---|---|
| 0, or both erased | 0 | starts the application |
| 1 (the application asked for an update) | | waits 300 s for one, then starts the application *(the 300 s: code only)* |
| 2 (an update has begun) | | waits for one without limit |
| any other, or 0 | not 0 | becomes 2, and restarts |
| any other | 0 | starts the application |

**Weak spots.** The records with these states are erased and written again, and a power cut within those few
milliseconds can leave a device that Bluetooth does not reach: the old one finds an
unknown state, and the new ones can lose the device type that their Bluetooth name comes from. The V221.1
migration has a longer one: a cut in about the first 0.4 s of its copy leaves no bootloader that starts.

## From 107 to 108

Start decision, page writer, final check, device table and normal answers are the same. New in 108:

| | 107 | 108 |
|---|---|---|
| Block (`51`) out of order | confirmed, or no answer at the end of a page; `52` is refused | `00 02 n`: `n` = expected minus received offset, in blocks (signed) |
| Flash error | block confirmed; `52` is refused | `00 03` |
| `50`, `51`, `52` without `3A` before | carried out | `00 01` |
| Pause of more than 25 s | the transfer goes on | `00 01`; after another `3A` it goes on at the expected block |
| Wrong XOR of `3A`, `50` | accepted | `00 00` |
| Wrong XOR of `51` | accepted | accepted: only the final sum finds it |
| `3A` for another channel than 2 | `41 00` | `00 01` |
| Application commands with a wrong XOR | no answer | answered with 00 |
| PA11 | not used | 300 ms high, 1.5 s low while it waits for an update; high before it starts the application |

PA11 probably drives a light; that is a guess from the pattern.

Two things a client should know about 108:

* The order check always accepts offset 0. If the answer to the first block gets lost and it is sent again, it is
  stored twice, and `52` is refused. Start again with `50`.
* After `00 03`, sending the block again works on the last page only. On any other page it is confirmed but
  not written, and `52` is refused. Start again with `50`.

Every answer to these commands begins with a 00 that the table leaves out. After it, a confirmation of `51` has four bytes
(the offset, low byte first) and a refusal two or three. Tell them apart by length: offset 0x200
is `00 02 00 00`.
marsemu's sender takes every unexpected answer as a refusal and stops; it does not resume.

## Not known

* What the official app sends and how it reacts to 108's refusals.
* Whether real devices start the watchdog by option bytes; none of the bootloaders feeds it.
* What V222.1's variant does differently in practice. Its code replaces an unknown device type by the
  HMA-1's, and it does not start an application when its record is erased *(code only)*.
