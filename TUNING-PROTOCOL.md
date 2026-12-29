# Tuning protocol

**Version `frc-tuning/1.1`.** This document is the contract. The Java in
[`util/TuningManifest.java`](src/main/java/frc/robot/util/TuningManifest.java),
[`util/TunableSpec.java`](src/main/java/frc/robot/util/TunableSpec.java),
[`util/TuningSwitch.java`](src/main/java/frc/robot/util/TuningSwitch.java),
[`util/LoggedTunableNumber.java`](src/main/java/frc/robot/util/LoggedTunableNumber.java)
and [`util/LoggedTunableBoolean.java`](src/main/java/frc/robot/util/LoggedTunableBoolean.java)
is one implementation of it. Where the two disagree, this file is right and the
code is a bug.

**1.1 added the runtime switch.** Live tuning used to be a `static final boolean`
compiled into the deployed code, so turning it on cost a rebuild and a redeploy.
It is now a topic anybody can write, defaulting off, and an attached FMS forces it
off. Everything 1.1 added is additive: a 1.0 client keeps working unchanged, and
`_Status/Writable` still means exactly what it always did. See
[The runtime switch](#the-runtime-switch).

A client team can implement against this document without reading any Java.

---

## Table of contents

- [The problem](#the-problem)
- [The one-paragraph version](#the-one-paragraph-version)
- [NetworkTables layout](#networktables-layout)
- [The runtime switch](#the-runtime-switch)
- [Telling a robot value from a client value](#telling-a-robot-value-from-a-client-value)
- [The manifest](#the-manifest)
- [What the robot enforces, no matter what the client does](#what-the-robot-enforces-no-matter-what-the-client-does)
- [What a client must do](#what-a-client-must-do)
- [Lifecycle: connect, reconnect, reboot, FMS](#lifecycle-connect-reconnect-reboot-fms)
- [Making a value permanent](#making-a-value-permanent)
- [What reaches the log](#what-reaches-the-log)
- [Replay](#replay)
- [Versioning](#versioning)
- [Declaring a tunable (robot side)](#declaring-a-tunable-robot-side)
- [What this protocol deliberately does not do](#what-this-protocol-deliberately-does-not-do)

---

## The problem

A gain lives in `Constants.java` as a `static final double`. Changing it means
editing Java, rebuilding, and redeploying, so only a programmer can do it and
only between matches.

Publishing that number to NetworkTables fixes the redeploy but not the rest. A
bare number is a number: no label, no unit, no minimum, no maximum, no step, and
no statement about whether changing it while the robot is moving is a normal
thing to do or a way to strip a gearbox. A client cannot draw a safe control from
that, and a person who does not write Java cannot be handed
`/Tuning/Shooter/kP` and be expected to do anything useful with it.

So the robot publishes a **manifest**: a machine-readable description of every
tunable it has, including the range the robot itself will enforce. A client reads
the manifest and builds its panel from it. Nobody hand-maintains a second copy of
the list, and the panel is correct for the code that is actually running on the
robot in front of you.

## The one-paragraph version

Every tunable has two topics. A client **writes** to `/Tuning/<key>`, which is a
request. The robot **publishes** `/Tuning/_Applied/<key>`, which is what it is
actually using after it has clamped the value to the declared range, checked that
live tuning is switched on, checked that no FMS is attached, and checked that this
particular value is one that may change while the robot is enabled. Only the
applied topic means anything. Live tuning is switched on by writing
`/Tuning/_Control/Enable`, which is the one protocol topic the robot reads and
which ships off. `/Tuning/_Manifest` describes every entry;
`/Tuning/_Status/*` says whether edits are being accepted at all;
`/Tuning/_Snapshot` is the paste-ready list of values that differ from the
deployed code, which is how a good number becomes a permanent one.

---

## NetworkTables layout

Everything lives under the table `/Tuning`. Keys beginning with an underscore
belong to the protocol; a tunable key may never begin with one.

| Topic | NT type | Written by | Meaning |
|---|---|---|---|
| `/Tuning/<key>` | `double` or `boolean` | **client** (and the robot, at boot and whenever a lockout lifts) | The **request**. What somebody has asked for. |
| `/Tuning/_Applied/<key>` | `double` or `boolean` | robot | The **answer**. What the robot is really using. |
| `/Tuning/_Manifest` | `string` | robot | JSON describing every entry. See [The manifest](#the-manifest). |
| `/Tuning/_ManifestRevision` | `int` | robot | Increments whenever `_Manifest` changes. Starts at 1. |
| `/Tuning/_Snapshot` | `string` | robot | Human-readable list of applied values that differ from the deployed code. |
| `/Tuning/_Status/Writable` | `boolean` | robot | `false` means every write is currently being ignored. |
| `/Tuning/_Status/TuningMode` | `boolean` | robot | The **position of the runtime switch**: what tuning would be if the robot were not on a field. |
| `/Tuning/_Status/FmsAttached` | `boolean` | robot | An FMS is attached. Forces `Writable` false. |
| `/Tuning/_Status/Enabled` | `boolean` | robot | The robot is enabled. Freezes every entry with `safeWhileEnabled: false`. |
| `/Tuning/_Status/Protocol` | `string` | robot | Protocol version, e.g. `frc-tuning/1.1`. |
| `/Tuning/_Status/SessionId` | `string` | robot | Opaque token, new every time the robot code starts. |
| `/Tuning/_Status/Overrides` | `int` | robot | **1.1.** How many applied values currently differ from the deployed code. |
| `/Tuning/_Status/TuningAvailable` | `boolean` | robot | **1.1.** `false` means this build has live tuning compiled out. No control topic exists and nothing can ever be written. |
| `/Tuning/_Status/CompiledTuningMode` | `boolean` | robot | **1.1.** Where the runtime switch starts on a freshly powered robot, i.e. the constant in the deployed code. |
| `/Tuning/_Status/ControlTopic` | `string` | robot | **1.1.** The topic to write to move the switch, or `""` when tuning is unavailable. Use this rather than hardcoding the path. |
| `/Tuning/_Control/Enable` | `boolean` | **client** | **1.1.** THE RUNTIME SWITCH. The one `_`-prefixed topic the robot reads. See [The runtime switch](#the-runtime-switch). |

`<key>` is the entry's `key` field from the manifest, and it may contain slashes:
`Shooter/kP` produces `/Tuning/Shooter/kP` and `/Tuning/_Applied/Shooter/kP`.
Keys contain no spaces and never start with `/` or `_`.

`Writable` is exactly `TuningMode AND NOT FmsAttached`, unchanged from 1.0, and
it stays true now that `TuningMode` is a runtime switch rather than a compiled
constant. It is published so a client can gray out its whole panel in one check
instead of recomputing the rule. It is published only, never read back.

**Exactly one `_`-prefixed topic is read by the robot: `_Control/Enable`.**
Writing to any other one, including `_Status/Writable`, changes nothing (though it
can corrupt what a second client sees, so do not). That single exception is
deliberately visible in the path: everything the robot publishes is under
`_Status/`, `_Applied/`, `_Manifest` or `_Snapshot`, and the one thing it consumes
is under `_Control/`.

**Rate.** The robot samples every request topic **once per robot loop** (20 ms by
default). Writes faster than that are coalesced and only the last value in a loop
is seen. A client dragging a slider should write on a timer or on release, not on
every mouse-move event.

---

## The runtime switch

**New in 1.1.** `_Status/TuningMode` used to report a `static final boolean`
compiled into the deployed code, so a team could only tune by rebuilding and
redeploying with it true. In practice that meant either shipping a season with
tuning permanently on, which is the unsafe state, or never tuning at all. The
switch now moves at runtime, so the deployed code is always the safe one and
turning tuning on is a deliberate act somebody performs and can undo in a second.

### Moving it

Write `true` to the boolean topic named by `_Status/ControlTopic`, which is
`/Tuning/_Control/Enable` in this version. Read the status topic rather than
hardcoding the path. In Elastic that is a Toggle Switch bound to the topic; in
Glass or AdvantageScope it is the same topic, edited in place. The robot publishes
the topic itself at startup with the correct starting value, so a control bound to
it shows the truth before anybody touches it.

The switch is deliberately **not** a tunable. A tunable is gated by the switch, so
a switch that was itself a tunable would have to be exempt from its own gate, and
that exemption is the "path around the lockout" this protocol refuses.

### The rules, in the order the robot applies them

1. **`_Status/TuningAvailable` is a hard override.** When it is `false` the
   control topic is never created, `_Status/ControlTopic` is `""`, and nothing can
   turn tuning on. A client must not offer a switch at all in that state.
2. **An attached FMS forces the switch off**, in that loop, and holds it off. The
   robot also writes `false` back into the control topic, so a dashboard shows the
   truth rather than a toggle reading ON while the robot ignores it, and so a
   `true` left standing cannot spring back to life the instant the match ends.
3. Otherwise the switch is whatever was last requested, starting from
   `_Status/CompiledTuningMode` on a freshly powered robot.

`_Status/TuningMode` reports the switch position, which is rule 3 without rule 2:
"the switch is on, the field is why you cannot type". `_Status/Writable` is the
answer that matters and is still exactly `TuningMode AND NOT FmsAttached`.

### How long it stays on

| Event | Does the switch survive it? |
|---|---|
| A code restart or redeploy | **Yes.** Redeploying is the most common thing that happens during a tuning session, and a switch that reset each time is a switch a team stops using in favor of leaving the compiled constant on for a season. |
| A power cycle | **No.** A robot that has been switched off and on again comes up running exactly the code that was deployed to it. This is the boundary between the pit and the field, and between one person and the next. |
| An FMS attaching | **No**, and it cannot be turned back on until the FMS is gone. |
| An FMS detaching | The switch stays **off**. Somebody has to turn it on again on purpose. |

A robot-side constant (`TUNING_SURVIVES_POWER_CYCLE`) can opt into surviving a
power cycle, for a team on a bench doing one mechanism all day. It is off by
default and a client cannot change it. A client must therefore never assume the
switch position it saw before a restart; read `_Status/TuningMode`.

### What a client must not do with it

- Do not write `true` automatically, on connect, on reconnect, or on a session
  change. Turning live tuning on is a decision a person makes, once, knowingly.
- Do not retry a write that did not take. If the switch will not move, an FMS is
  attached or the build has tuning compiled out, and both are answers, not errors.
- Do not present the switch as "connected/disconnected" or fold it into a
  connection indicator. It says whether an edit can reach a mechanism.

---

## Telling a robot value from a client value

Two rules, and between them there is no ambiguity.

1. **By topic.** `_Applied/*`, `_Manifest`, `_ManifestRevision`, `_Snapshot` and
   `_Status/*` are published by the robot and are authoritative. `/Tuning/<key>`
   is the request channel, and in normal operation everything on it came from a
   client.

   The robot writes a request topic in exactly two situations, and both are it
   telling the truth rather than issuing a command. **At startup** it seeds every
   request topic with the value compiled into the deployed code, so a client that
   connects to a freshly booted robot sees the real starting number instead of a
   zero. **On the loop a lockout lifts** it writes back what it is actually using,
   for the reason in [The FMS detaches](#the-fms-detaches). It also forces
   `_Control/Enable` to `false` while an FMS is attached. A client must therefore
   treat a request topic as something the robot may correct, and must render
   `_Applied` rather than its own last write; a client that fights the robot for
   the request topic produces a control that snaps back while you drag it.

2. **By comparison.** If `/Tuning/<key>` and `/Tuning/_Applied/<key>` are equal,
   the request was accepted. If they differ, the robot did not take it, and
   `_Status` says why. Read the table top to bottom and stop at the first row that
   matches; the gates are applied in that order:

   | `/Tuning/<key>` vs `_Applied` | `_Status/Writable` | `_Status/Enabled` | Entry | What happened |
   |---|---|---|---|---|
   | differ | `false` | any | any | Locked out. The write was read and **discarded**. |
   | differ | `true` | `true` | `safeWhileEnabled: false` | **Held.** It will be applied at the next disable. |
   | differ | `true` | any | any | **Clamped** to `min`/`max`, or the request was not a finite number. |
   | equal | any | any | any | The robot is using that value. On a freshly booted robot this is the deployed default, because the robot seeded the request topic with it. |

A client must render `_Applied` as the current value of the control. Rendering
its own last write as the current value is how a panel ends up lying about a
robot that clamped it.

---

## The manifest

`/Tuning/_Manifest` is a single JSON document, republished whenever the set of
entries changes (in practice, once, on the first loop after boot). NT4 hands a
newly-subscribed client the current value of every topic it subscribes to, so a
client that connects an hour after boot still receives the manifest immediately.
It does not have to wait for a change, and it must not.

```json
{
  "protocol": "frc-tuning/1.1",
  "revision": 1,
  "root": "/Tuning",
  "tuningMode": false,
  "tuningAvailable": true,
  "switchable": true,
  "controlTopic": "/Tuning/_Control/Enable",
  "entries": [ ... ]
}
```

| Field | Type | Meaning |
|---|---|---|
| `protocol` | string | `frc-tuning/<major>.<minor>`. See [Versioning](#versioning). |
| `revision` | int | Matches `/Tuning/_ManifestRevision` at the moment this document was published. |
| `root` | string | The table everything hangs off. Always `/Tuning` in this version, but read it rather than assuming it. |
| `tuningMode` | bool | Where the runtime switch **starts** on a freshly powered robot, i.e. the constant in the deployed code. It is deliberately the compiled value and not the live one: this document is published once per boot, so a value that moves at runtime would be a lie the moment somebody flipped the switch. The live answer is `_Status/TuningMode`. |
| `tuningAvailable` | bool | **1.1.** `false` when live tuning is compiled out of this build entirely. |
| `switchable` | bool | **1.1.** `true` when the robot has a runtime switch, which is what tells a 1.0 client that `tuningMode` above is only a starting position and it must read `_Status/TuningMode` for the live one. |
| `controlTopic` | string | **1.1.** The topic that moves the switch, or `""` when tuning is unavailable. |
| `entries` | array | One object per tunable, in the order the robot code declares them. |

### An entry

```json
{
  "key": "Shooter/kP",
  "path": "/Tuning/Shooter/kP",
  "applied": "/Tuning/_Applied/Shooter/kP",
  "label": "Shooter P gain",
  "group": "Shooting",
  "type": "number",
  "unit": "volts per rotation/sec of error",
  "min": 0.0,
  "max": 2.0,
  "step": 0.005,
  "default": 0.1,
  "safeWhileEnabled": true,
  "declared": true,
  "constant": "ShooterConstants.kP",
  "description": "How hard the shooter pushes to fix a speed error. Higher recovers from a shot faster; too high makes the wheel buzz and overshoot."
}
```

| Field | Type | Always present | Meaning |
|---|---|---|---|
| `key` | string | yes | Identity. Unique across the manifest. No spaces, no leading `/`, no leading `_`. |
| `path` | string | yes | The full NT path to **write** to. Use this rather than concatenating `root` and `key` yourself. |
| `applied` | string | yes | The full NT path to **read** the robot's real value from. |
| `label` | string | yes | What to show a person. Defaults to the last segment of `key` when nobody wrote one. |
| `group` | string | yes | Tab or folder. Defaults to the first segment of `key`, and is often set to something else on purpose: the entry above is keyed `Shooter/kP` but grouped `Shooting`, because a person tuning shots wants the shooter, turret and indexer knobs on one tab. |
| `type` | string | yes | `"number"` or `"boolean"`. Decides both the control and the NT topic type. |
| `unit` | string | yes, may be empty | Plain words: `"amps"`, `"degrees"`, `"volts per rotation/sec"`. Not a symbol grammar; display it verbatim. |
| `min` | number | yes | Lowest value the **robot** will act on. Finite. |
| `max` | number | yes | Highest value the **robot** will act on. Finite, and never below `min`. |
| `step` | number | yes | Suggested increment for a stepper or slider. `0` means the client decides. |
| `default` | number or bool | yes | The value compiled into the deployed code. Every reboot returns here. Always within `[min, max]`. |
| `safeWhileEnabled` | bool | yes | `false` means the robot freezes this value while enabled. See below. |
| `declared` | bool | yes | `true` when a human wrote this entry's metadata. See below. |
| `constant` | string | yes, may be empty | Where the permanent copy lives, e.g. `ShooterConstants.kP`. Empty when nobody wrote it down. |
| `description` | string | yes, may be empty | One line, in English, for somebody who does not know what the constant does. |

For a `"boolean"` entry, `min` is `0`, `max` is `1`, `step` is `1`, and `default`
is a JSON boolean rather than a number. Its topics are boolean topics.

### `safeWhileEnabled`

`true` for a value whose whole purpose is to be changed while the mechanism is
running: a PID gain, a feedforward term, the speed of a wheel or a roller, a trim.
Live tuning would be pointless otherwise.

`false` for a value whose change is dangerous on a moving robot: a **current
limit**, a **soft limit**, a **gear ratio**, a **mechanism zero**, and a **preset
position** (a height or an angle that a button or an auto goes to). The robot
freezes these while enabled and applies the pending edit at the next disable. A
client must show such an entry as *pending* rather than applied while
`_Status/Enabled` is true, and should say so in words, because the operator will
otherwise conclude the robot ignored them.

### `declared`

`true` when a human wrote the metadata: the label, the unit, the range and the
description are all real and can be trusted.

`false` for a tunable declared through the older metadata-free constructors. No
mechanism in this template uses them any more, so a `declared: false` entry on a
robot running this code came from a team's own code; a client must still handle
one, because that is exactly where it will meet it. The robot still clamps it, so
it is still safe, but its bounds are a **backstop** rather than a considered range:
plus or minus 1000, widened if the deployed default is bigger than that. A client
must not draw a confident-looking slider across that range. Render an undeclared
entry as a plain number box, use the label as the only name available, and say
that nobody has documented it.

---

## What the robot enforces, no matter what the client does

These are properties of the robot, not requests to the client. A client with a
bug, a client built against an older manifest, a stale value replayed by a
reconnecting laptop, and a hostile process on the robot's network all hit the same
wall. NetworkTables is unauthenticated: anything that can reach the robot can
write these topics. That is precisely why none of the following lives in the
client.

1. **No writes take effect while an FMS is attached.** `DriverStation.isFMSAttached()`
   gates every value. There is no override, no bypass topic, and no "expert mode".
2. **No writes take effect while the runtime switch is off**, which is how the
   template ships and what a robot returns to on every power cycle. A team that
   changes nothing gets exactly the behavior of the deployed code, every time,
   with no dependency on whether a dashboard is connected or what somebody typed
   into it an hour ago. The switch is a gate in front of the values, not a path
   around anything: each tunable independently re-checks `isFMSAttached()` on the
   path a mechanism actually reads through, so rule 1 holds even if the switch
   itself is someday rewritten by somebody who has not read it.
3. **Every numeric read is clamped to `[min, max]` on the robot.** The clamp is in
   `LoggedTunableNumber.get()`, on the path every mechanism actually uses, not in
   the client and not at the moment of the write. A value outside the range cannot
   reach a motor controller. Bounds drawn in a user interface are a courtesy to
   the person using it; they are not enforcement.
4. **A non-finite request is replaced by the deployed default.** NaN survives a
   clamp (every comparison against NaN is false) and then propagates silently into
   a motor controller, so it is rejected outright rather than clamped.
5. **An entry with `safeWhileEnabled: false` is ignored while the robot is
   enabled** and picks up the pending edit at the next disable.
6. **An edit never starts a mechanism, but a running one uses it at once.** There is
   no change callback and no listener API anywhere in the implementation. A
   subsystem notices a new value by polling from its own `periodic()`, every 20 ms.
   So an edited gain, speed, or trim reaches a mechanism that is moving or holding
   on the next loop, and people must stand clear of an enabled robot while
   somebody tunes it. Preset positions are declared `safeWhileEnabled: false`,
   because the state machine asks for its position on every loop and an edit would
   move the mechanism.
7. **Bounds are validated when the tunable is declared, on the robot, at
   construction.** A range that does not contain its own default, an infinite
   bound, a negative step, a key that collides with the protocol's own topics, or
   a declared entry with no description all throw during subsystem construction,
   which means `./gradlew test` and `simulateJava` catch them on a laptop rather
   than at an event.

Rules 1, 3, 4 and 5 also apply to the request the robot compares against for
change detection, so a client hammering an out-of-range value does not make the
subsystem re-apply identical gains over CAN fifty times a second.

---

## What a client must do

**MUST**

- Read `/Tuning/_Status/Protocol` (or the manifest's `protocol` field) and refuse
  to drive a robot whose **major** version it does not understand.
- Build its entire control surface from `_Manifest`. Never hardcode a key, a
  label, or a range. Defaults and some ranges follow the hardware the robot's
  code selects in `Constants.Hardware` (a NEO and a Kraken X60 get different
  current-limit defaults and ceilings, for example), so two robots built from
  the same template can publish the same key with different defaults and
  ranges.
- Write only to an entry's `path`, using the NT type its `type` field names.
  Writing a double to a boolean topic is an NT type error and the write is
  refused.
- Never write to `_Applied/*`, `_Manifest`, `_ManifestRevision`, `_Snapshot`, or
  `_Status/*`. Nothing reads them back, so such a write cannot change the robot,
  but it can corrupt what a second client sees. `_Control/Enable` is the one
  exception, and only in response to a person asking for it; see
  [The runtime switch](#the-runtime-switch).
- Hide any control that would turn tuning on when `_Status/TuningAvailable` is
  `false`. That build has no switch and nothing to write to.
- Display the value from the entry's `applied` topic as the control's current
  value, not its own last write.
- Present the panel as read-only when `_Status/Writable` is `false`, and say which
  of `TuningMode` or `FmsAttached` is the reason.
- Mark an entry with `safeWhileEnabled: false` as **pending** while
  `_Status/Enabled` is `true`, rather than showing the edit as applied.
- Mark an entry with `declared: false` as undocumented, and not draw a bounded
  slider for it.
- Treat a change in `_Status/SessionId` as a robot restart: discard every cached
  value and re-read the manifest. See [Lifecycle](#lifecycle-connect-reconnect-reboot-fms).
- **Never automatically re-send a cached edit.** Not on reconnect, not on restart,
  not on a session change. A person asked for that number once, on a robot that no
  longer exists; asking them again costs one click.

**SHOULD**

- Clamp and step in the interface too. The robot's clamp is the enforcement, but a
  control that cannot express an impossible value is kinder than one that snaps
  back.
- Write on release or on a timer, not on every drag frame. See
  [Rate](#networktables-layout).
- Show `unit` next to the number and `description` on hover or beneath the label.
  Those two fields are the entire reason a non-programmer can use this.
- Show `constant` somewhere, because it is the answer to "where do I put this so
  it survives a reboot".
- Group controls by `group`, in manifest order within a group. Manifest order is
  declaration order, which is the order a person reads the robot code in.
- Offer a per-entry "reset to deployed value" that writes `default`.
- Surface `_Snapshot` prominently. It is the deliverable of a tuning session.

**MUST NOT**

- Implement a "write while the FMS is attached" path, a queue that replays edits
  once the FMS detaches, or any other mechanism whose purpose is to get a value
  onto a robot that is on a field. The robot will discard them; a client that
  pretends otherwise is lying to its operator.
- Write `_Control/Enable` on its own initiative: on connect, on reconnect, on a
  session change, or to "restore" the state it saw last time. Turning live tuning
  on is a decision a person makes knowingly, once, and a client that makes it for
  them has turned the safe default back into the state this whole design exists to
  avoid.

---

## Lifecycle: connect, reconnect, reboot, FMS

### First connect

Subscribe to `/Tuning/` and everything below it. NT4 delivers the current value of
every subscribed topic on subscription, so `_Manifest`, `_ManifestRevision`, every
`_Status` topic, every `_Applied/<key>` and every request topic arrive without
anything having to change first. Build the panel from `_Manifest`. If `_Manifest`
has not arrived, the robot has not completed its first loop yet; wait, do not
invent entries.

### Reconnect (the robot never rebooted)

`_Status/SessionId` is unchanged. Every value the robot had applied is still
applied, and NT redelivers all of it. Re-read `_ManifestRevision`; if it differs
from the one you had, re-read `_Manifest`. Rebuild the panel from what the robot
reports and do not re-send anything you had cached.

### Robot reboot or code redeploy

`_Status/SessionId` changes. Every VALUE is back to the deployed defaults:

- Every request topic is re-seeded by the robot with the entry's `default`.
- Every `_Applied` topic reports the `default`.
- `_ManifestRevision` restarts at **1**.
- `_Snapshot` reports that nothing has been changed.

A live edit does not survive a reboot. That is the correct default and it is the
whole reason [Making a value permanent](#making-a-value-permanent) exists.

The SWITCH is the one thing that may not have reset. A code restart or redeploy
keeps it where it was; a power cycle returns it to `_Status/CompiledTuningMode`.
`_Status/SessionId` changes either way, so it does not distinguish the two, and a
client must not guess: read `_Status/TuningMode`. See
[The runtime switch](#the-runtime-switch).

Note the consequence: `_ManifestRevision` is monotonic **within one session only**.
A client must not use it to detect a reboot, because after a reboot it is 1 again,
which is lower than what the client last saw. `_Status/SessionId` is the only
reliable restart signal.

### The FMS attaches mid-session

`_Status/FmsAttached` goes true and `_Status/Writable` goes false in the same loop.
`_Status/TuningMode` follows one loop later, because attaching an FMS turns the
switch itself off rather than merely overriding it. The robot also writes `false`
into `_Control/Enable`. From that moment:

- Every write is read, sanitized, and **discarded**. The robot deliberately tracks
  the discarded request so that a value typed in the pit cannot spring to life the
  instant the robot leaves the field.
- **Values already applied stay applied.** The robot does not revert to the
  deployed constants when the FMS attaches. A team that tuned a gain in the pit,
  watched it work, and then drove onto the field plays the match with the gain
  they tuned, not with a number that silently changed underneath them at the worst
  possible moment.

That second point is a real hazard as well as a real convenience, and a client
must help with it: while `FmsAttached` is true, show `_Snapshot`, because it is
the list of every value that is **not** what is in the deployed code. If that
list is not empty going into a match, somebody should know why. The robot also
records the snapshot into the match log, so the question is answerable afterward
either way.

### The FMS detaches

`Writable` is `TuningMode AND NOT FmsAttached` as always, but `TuningMode` is now
**off**, because the FMS turned the switch off when it attached. So writes stay
ignored until a person turns tuning back on. That is intentional: a robot coming
off a field is not a robot anybody has yet decided to tune.

Edits made during the lockout are gone, not queued. On the loop the lockout
lifts, the robot **writes the value it is actually using back into every request
topic** and re-baselines its change detection against that.

That last part is load-bearing rather than tidying. Discarding an edit means the
robot absorbs it into what it has already seen, and that is also what change
detection compares against, so without the re-seed a number standing in a request
topic could never be seen as a change again: a value typed while tuning was off
would still do nothing after tuning was turned on, and the only escape would be to
type something else and type it back. It is worse for a boolean, where "type
something else and type it back" is the only two values there are, so a toggle
flipped during the lockout would read ON over a robot running OFF. After the
re-seed, `/Tuning/<key>` and `/Tuning/_Applied/<key>` agree again, which is what
this document tells a client to read as "the robot is using this", and the next
thing a person types is genuinely new and is honored.

The same lift happens when the runtime switch is turned on, not only when an FMS
detaches. Any transition from not-writable to writable does it.

---

## Making a value permanent

A live edit lives in the robot's RAM and dies at the next reboot. That is correct:
a value that only exists because somebody typed it is invisible state that is not
in source control, was never reviewed, and cannot be reproduced. But a team that
has found a good number needs to keep it, and the path has to be short enough that
they actually walk it at 11pm in a pit.

**The path is `/Tuning/_Snapshot`.**

The robot continuously writes a plain-text list of every applied value that
**differs** from the value compiled into the deployed code, naming for each one
the constant it belongs in:

```
# Tuning snapshot: live values that DIFFER from the deployed code.
# Paste each number into the named constant in Constants.java, redeploy,
# and switch live tuning back OFF. Nothing on the robot
# edits Java for you, and nothing here survives a reboot.
Shooter/kP = 0.14   -> ShooterConstants.kP   (deployed 0.1)
Shooter/TrimRps = 2.5   (deployed 0.0)
```

Entries whose applied value equals the deployed default are omitted, so an
untouched robot produces a snapshot that says so in one line. An entry with an
empty `constant` field appears without the `->` clause, which is the robot saying
"this one has no home in `Constants.java`, and the description explains what to do
with it instead".

**The workflow:**

1. Turn the runtime switch on by writing `_Control/Enable`. No redeploy.
2. Tune. Watch `_Applied`, not what you typed.
3. Read `_Snapshot`. Copy it, photograph it, or export the match log; it is also
   recorded there, so a team that packed up without copying it can still recover
   the numbers afterward.
4. Paste each number into the constant the snapshot names, in
   [`Constants.java`](src/main/java/frc/robot/Constants.java).
5. Turn the switch back off.
6. `./gradlew test`, then deploy.

Until step 4, the robot is running something its own source code does not say.
`_Status/Overrides` counts those values and the robot names each one on the driver
station as it crosses in either direction, so this is loud rather than silent. A
client should show that count wherever it shows the panel.

**Nothing on the robot rewrites Java, and nothing in this protocol ever will.**
A tool that edited `Constants.java` from a dashboard would put values into source
control that no human read, reviewed, or was even in the room for, and it would do
it on a robot, at an event, minutes before a match. A number worth keeping is worth
one person typing it. The snapshot exists so that typing it takes thirty seconds
and no guessing.

A client is welcome to render the snapshot nicely, offer to copy it to the
clipboard, or export it as a file. A client must not offer to write it into the
robot's source.

---

## What reaches the log

Everything here is also recorded through AdvantageKit, so a match log answers
"what was tunable, inside what bounds, and what was it actually running?" months
later. Paths as AdvantageScope shows them:

| Log field | What it is |
|---|---|
| `AdvantageKit/NetworkInputs/Tuning/<key>` | The **request**. Recorded automatically because the request topic is an AdvantageKit dashboard input. |
| `AdvantageKit/RealOutputs/Tuning/Applied/<key>` | The **applied** value. This is the one worth having: it differs from the request exactly when a clamp, a lockout or a freeze did something the operator did not expect. |
| `AdvantageKit/RealOutputs/Tuning/Manifest` | The manifest JSON, written when it changes. |
| `AdvantageKit/RealOutputs/Tuning/ManifestRevision` | Its revision. |
| `AdvantageKit/RealOutputs/Tuning/Snapshot` | The snapshot text, written when it changes. |
| `AdvantageKit/RealOutputs/Tuning/SessionId` | The session token, written once at startup. |
| `AdvantageKit/RealOutputs/Tuning/Enabled` | Whether edits were reaching mechanisms. Written every loop. |
| `AdvantageKit/RealOutputs/Tuning/EnabledReason` | Why, in words: the switch, or an attached FMS. Written on change. |
| `AdvantageKit/RealOutputs/Tuning/OverrideCount` | How many values differed from the deployed code. Written every loop, so it cannot be missed by scrubbing to the wrong timestamp. |
| `AdvantageKit/RealOutputs/Tuning/OverriddenKeys` | Which ones. Written on change. |

The build also records `TuningAvailable` and `TuningModeAtBoot` as log METADATA,
because neither can change while the code is running and they are the first two
things to check when a log does not match the constants somebody is reading.

In a replayed log these appear under `ReplayOutputs/` instead of `RealOutputs/`.

---

## Replay

In `Mode.REPLAY` the request topics are read **from the log**, not from
NetworkTables, because `LoggedNetworkNumber` and `LoggedNetworkBoolean` are
AdvantageKit dashboard inputs. A replayed run therefore reproduces the same
applied values the robot used at the time, including anything that was typed on a
dashboard mid-match. This is the property that makes tuning compatible with
deterministic replay: a match where somebody changed a gain replays as a match
where somebody changed a gain.

A client is not involved in replay and cannot affect it.

---

## Versioning

`frc-tuning/<major>.<minor>`.

- **Minor** increments for an additive change: a new field on an entry, a new
  `_Status` topic, a new optional document field. A client written against an
  earlier minor version of the same major version keeps working and ignores what
  it does not recognize.
- **Major** increments when an existing key changes meaning or disappears. A
  client **must** refuse to drive a robot whose major version it does not know,
  because the failure mode of guessing is a control that writes the wrong number
  to the wrong mechanism.

Clients must ignore unknown fields and unknown `_Status` topics rather than
treating them as errors.

**1.1** added, all additively: the `_Control/Enable` topic; the
`_Status/TuningAvailable`, `_Status/CompiledTuningMode`, `_Status/ControlTopic`
and `_Status/Overrides` topics; and the `tuningAvailable`, `switchable` and
`controlTopic` fields on the manifest document. `_Status/TuningMode` now reports
the runtime switch position instead of a compiled constant, which is why
`Writable = TuningMode AND NOT FmsAttached` still holds and a 1.0 client needs no
change; the constant it used to report is `_Status/CompiledTuningMode`.

---

## Declaring a tunable (robot side)

For the team writing the robot code. This is the only part of the document that is
about Java.

```java
private final LoggedTunableNumber kP = new LoggedTunableNumber(
    TunableSpec.number("Shooter/kP", ShooterConstants.kP)
        .label("Shooter P gain")
        .unit("volts per rotation/sec of error")
        .range(0.0, 2.0)
        .step(0.005)
        .constant("ShooterConstants.kP")
        .describe("How hard the shooter pushes to fix a speed error. Higher "
                + "recovers from a shot faster; too high makes the wheel buzz.")
        .build());
```

and then, in `periodic()`:

```java
if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged()) {
    io.setGains(kP.get(), kI.get(), kD.get());
}
```

`hasChanged()` is a poll, not a callback, and that is deliberate. See rule 6 in
[what the robot enforces](#what-the-robot-enforces-no-matter-what-the-client-does).
Use `|` rather than `||` so every tunable is actually polled. `||` short-circuits,
so the moment one of them reports a change the rest are not asked at all that
loop, and a second gain edited in the same breath is applied a loop late or not
until the next time anything else moves.

- **`range` and `describe` are required.** `build()` throws without either of
  them, and it throws again if the range does not contain the deployed default.
  The range is required rather than defaulted because `declared: true` tells a
  client the bounds are considered and safe to draw a slider across; a declared
  entry that quietly inherited the plus-or-minus-1000 backstop would be that
  promise, broken, on a control somebody drags.
- **`.unsafeWhileEnabled()`** marks a current limit, a soft limit, a gear ratio, a
  mechanism zero, or a preset position. The robot then freezes it while enabled. **Mark
  every preset position of your own mechanism**: without the mark, typing a new height or
  angle moves an enabled mechanism at once. Gains, feedforwards, the speeds of wheels and
  rollers, and trims are not in this category, and marking one would defeat the point of
  tuning it.
- **`TunableSpec.bool(key, default)`** is the boolean equivalent, used with
  `LoggedTunableBoolean`.
- **The old two-argument constructors still work.** `new LoggedTunableNumber("Arm/kP", ArmConstants.kP)`
  compiles and behaves exactly as it did, and produces a `declared: false` entry
  with the plus-or-minus-1000 backstop and an assumption of `safeWhileEnabled: true`.
  No mechanism in this template uses them any more, but they are kept so that a
  team's own code, written against an earlier copy of this template, still
  compiles. That assumption is correct for a gain and only for a gain: **a tunable
  that is not safe to change while enabled must declare a spec**, because the
  robot cannot infer it and guessing wrong here is the failure this whole protocol
  exists to prevent.

Every mechanism in the template now declares full specs, and
[`Shooter.java`](src/main/java/frc/robot/subsystems/shooter/Shooter.java) is the
worked example: copy it when you add a mechanism of your own. The values marked
`unsafeWhileEnabled()` across the template are exactly the current limits (supply
and stator), the soft limits (minimum and maximum travel), and the preset positions of
the arm, the elevator, the wrist, the climber, and the intake; everything else is a gain,
a feedforward, a speed, a tolerance, or a timing, and is applied immediately. The shooter
has no preset position, so for one, copy a preset of
[`Arm.java`](src/main/java/frc/robot/subsystems/arm/Arm.java).

---

## What this protocol deliberately does not do

- **It does not persist a value across a reboot.** See
  [Making a value permanent](#making-a-value-permanent).
- **It does not edit Java.** Same section.
- **It does not authenticate anybody.** NetworkTables is unauthenticated, and any
  device on the robot's network can write any topic. This protocol assumes that
  and puts every bound on the robot, where it holds regardless of who is writing.
- **It does not offer callbacks.** A value changing must never be able to command
  a mechanism by itself.
- **It does not let a client discover a tunable that is not in the manifest.** If
  it is not in the manifest, the robot did not declare it, and writing to a made-up
  key under `/Tuning/` creates an NT topic that nothing on the robot reads.
- **It does not survive a major version mismatch.** By design; see
  [Versioning](#versioning).
