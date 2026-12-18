# Changelog

## 3.5.10 (beta)

- A train that waited behind another while that one stood or was docked no longer passes through it as soon as it
  moves off. The safeguard counts only the time a train is held up by a train on the move; before, the whole wait
  counted, so a queued train often passed through the train ahead the moment it pulled out of its station (about one
  pass-through in five on the IB server).
## 3.5.9 (beta)

- The log measures departures: every minute, how long trains stood after undocking before they pulled out (median,
  p90, longest), and a line naming what held any train that stood a second or more.

## 3.5.8 (beta)

- A train queued behind another at a station no longer passes through it as it pulls out: the check now looks at the
  leaving train's cars on the queued train's path (3.5.7 still missed it when the queued train was going to that same
  station).

## 3.5.7 (beta)

- **The 3.5.6 fix now works where it mattered most:** a train queued behind another at a station no longer passes
  through it as it pulls out. 3.5.6 recognised the train ahead only once the queued train had been let onto its track.
- The traffic monitor says "1 self-driving train" and "1 jam passed through" in the singular.

## 3.5.6 (beta)

- **A train no longer passes through the train ahead of it as that one drives off.** A train queued behind another
  could pass through it while the leader pulled slowly out of a station, which logged a needless pass-through warning.
  It now waits for the leader to drive on.
- The locomotive card and the traffic monitor say the same thing when traffic control is off.

## 3.5.5 (beta)

- **Trains drive onto new track right away.** A train sent over track built moments before could stand for up to
  30 s, because Auto Trains noticed new track only every 30 s. It now notices it as soon as a train's route uses it.

## 3.5.4 (beta)

- **Trains no longer derail when the world loads.** Trains that were passing through each other when the game saved
  could collide in the first moment after loading, before Auto Trains let them pass, and derail. They now pass
  through each other from the first moment. Trains already derailed still need re-railing by hand.

## 3.5.3 (beta)

- **Trains no longer drive round a roundabout without leaving it.** A switch stayed set for a train that stood on the
  track before it, even one that never moved, so trains that got going again passed their exit set the wrong way and
  went round again. Now only a train that is over the switch, or moving toward it ahead of the other train, keeps it
  set its way.

## 3.5.2 (beta)

- **`/at unjam` no longer leaves trains inside each other.** A held-up train used to pass through everything in its
  way until the unjam window ended, so trains drove into the queues ahead of them and many ended inside another train,
  where they stayed stuck. This refilled a roundabout on a large server an hour after it had been cleared. A held-up
  train now passes through only until it is clear of other trains and of switches and crossings, as in any other
  pass-through.
- **Trains waiting behind a train that keeps leaving later now name it.** A train that has to leave later because a
  move doesn't fit until then now names the train whose booking it is behind. The deadlock safeguard can then see
  trains waiting on each other and pass one through. 3.5.1 named only one of the two kinds of these waits.
- **A passing train is checked for still being inside another train by where the vehicles are**, not by which track
  piece they are on. On very short track pieces it could otherwise stop passing while still inside another train.

## 3.5.1 (beta)

- **A full roundabout no longer stays full.** Trains at the head of a roundabout's queues could stand nose-first in each
  other's way out, each planning to leave after the other, and push each other's departure later every few seconds,
  for hours. Their waits named no train, so the deadlock safeguard never saw them, and only `/at unjam` cleared the
  ring. The waits now name the train they are behind, so the safeguard passes one through as in any other deadlock,
  and a train whose departure keeps moving away passes through what is in its way after a minute (logged as
  "STUCK PASSED THROUGH").
- **Smaller log in a jam.** A jam of 60 trains wrote about 5 MB of wait descriptions a minute, so the log kept only
  half an hour. A waiting train is now described again only when what it waits for changes, or every 5 minutes, and
  long lists of bookings are cut to 12.
- **Less work for the server:** the map of switches and crossings is rebuilt only when tracks are built or removed,
  not every 30 seconds.
- `/at unjam` says so when the time given isn't a number or is outside 10 to 600 seconds.

## 3.5.0 (beta)

- **Less work for the server.** The checks behind every grant looked at every train for every track, switch and
  crossing; they now look only at the trains that hold it. Routes are indexed only when they change, train names are
  worked out once a frame, the follow distance walks a train's path once, and telemetry is written on a worker thread.
  Decisions are the same as before. Auto Trains was about 8 % of a busy server's frame time, so expect a smaller share,
  not a faster server overall.
- **Jams clear again.** 3.4.0 stopped trains that were held where they stand from passing through after the safeguard's
  wait, and networks locked up into large jams. That's reverted. A train stuck behind a parked train (self-driving off,
  not docked) now passes it after the safeguard's wait even when the parked train stands in a station; before, it
  waited for good. A train passing through now carries on until it is clear of every other train, so two trains are no
  longer left standing inside each other.
- **No more log storms.** A train passing through other trains could write hundreds of thousands of "CROSSING" warnings
  in a minute. Each problem is now logged once, then at most once a minute while it lasts.
- **Own log file.** Auto Trains now writes its full log to `Saved/Logs/AutoTrains/AutoTrains.log` (rolled at 64 MB,
  four files kept). The game's log keeps only the first line of warnings and errors, settings and commands.
- **Derailments are logged** ("DERAILED"), with where the train was, how fast, and whether trains were passing through
  each other or a switch was set close to another train just before.
- The log has a new line every minute, "game thread", with how many milliseconds each part of Auto Trains took.

## 3.4.1 (beta)

- **Detailed log no longer fills the disk.** The telemetry CSV it writes was one file per session with no limit, and a
  big network wrote 10-30 GB a day. It now starts a new file every 256 MB and deletes the oldest telemetry files to
  keep the folder under 2 GB, so the newest hours are always there to report. `faults.log` moves to `faults-old.log`
  once it reaches 16 MB.

## 3.4.0 (beta)

- **Trains take gaps at junctions.** A train no longer waits for the train in front of it to be completely off a switch
  or crossing. Once that train is leaving and is certain to be out before this one can get there, this one is let go,
  so it starts rolling while the other is still clearing, like merging into traffic. "Certain" comes from what the
  other train can't avoid (how far it is cleared to drive, and how hard the trains ahead of it could possibly brake),
  never from predictions. If that ever fails while the train can still stop, it stops; if it can't, it passes through and the log
  gets a warning ("CLEAR IN TIME MISSED") to report.
- **Queues start together.** A train standing behind a train that has just moved off is planned to follow it right
  away, instead of waiting until the leader is 30 m away and the next planning round has come in. A train ahead
  through a junction is followed in at any speed, also while its last cars are still coming on from the other track.
- **The plan's order is kept inside junctions.** Two trains whose routes cross inside one junction (for example a
  roundabout) now go in the order their plans have, instead of whichever was let in first taking the whole junction.
- **Junctions aren't held long before they're needed.** A train starting from a stand is given the junctions ahead
  from the speed it can actually reach soon, not from top speed, so it no longer keeps a junction a kilometre away
  closed while it gets going.
- **Passed reservations are let go at once.** A train's reservation of a switch or track counts only until its last
  car is past, not until the next planning round.
- **Fewer trains passed through by mistake.** A train held where it stands (it has no plan while it is held) was passed
  through a train crossing in front of it after 5 seconds of an ordinary wait. It now waits; the 5 seconds count from
  when its plan has it go.
- The log has a new line every minute, "junction flow", with how long switches and crossings stand empty between two
  trains.

## 3.3.0 (beta)

- **Push-pull lines run.** Trains with a locomotive at each end, sharing one track with dead-end stations at both ends,
  could deadlock: on a water line with two stations at each end of one track, two trains stopped for good. Several
  planner faults showed up in offline simulations of such lines and are fixed:
  - A train told to wait in its platform until another had passed drove out anyway and stopped in that train's way.
  - A train leaving its platform while another was due at the switch ahead could find no plan and stood for good.
  - A train pulling out slowly was planned as if it cleared the switch at top speed.
  - A train already rolling past its stop point got no place to stop short of the switch.
  - A train planned onto the single track a moving train needed to get out of its station.
  - At a passing loop a train could ignore the other train's plan and drive onto the single track toward it.
  - A train braking for a wait just ahead could lose that wait from its plan and drive on.
- The simulated layouts now run without stalls: the water line with one to three trains for 4 hours, nine trains on
  a 1 km line with five stations at each end, five trains on a line with two passing loops, and eight trains on three
  branches joined in a triangle.
- **Timetables on such a line:** two trains whose timetables swap two stations (one going A to B while the other goes
  B to A) can never pass on one track, whatever the traffic logic does. Give every train the same round of stations,
  each starting at a different one, or let Smart Trains (0.69.0 or later) dispatch them.

## 3.2.0 (beta)

- **Trains queue at their station instead of on the main line.** A train waiting for a standing or docked train ahead
  (for example one unloading at the station it is heading for) waited before the whole junction in front of that
  station if it couldn't stand clear of every switch there, which could be out on the main line. It now pulls in right
  behind the standing train, even onto a switch, when no other train is planned over the switches it would stand on.
- **Trains standing in a station are never passed through.** A train standing in a station with its autopilot off
  (for example one Smart Trains keeps waiting at its factory) counted as parked, and a train queueing behind it could
  pass through it. A stop in a station is now treated like a dock.
- **Fewer false "IDLE" reports.** Time spent docked no longer counts as standing idle, so a train that has just left
  its station after unloading isn't reported as having stood idle for the whole dock.

## 3.1.0 (beta)

- **Trains keep moving.** Trains still plan never to meet, but when a plan goes wrong a train no longer stands and
  waits it out. A train held up 5 seconds past when its plan had it move off now drives on through the train in its
  way, and the log gets a warning ("PASSED THROUGH") so it can be reported. Trains waiting as planned keep waiting,
  and a train queuing behind a standing or docked train (for example for its station) waits its turn: the train at
  the front of the queue passes, or leaves. Deadlocks and trains stuck behind one that won't move are now passed after
  the same 5 seconds instead of a minute. The setting **Pass through after (seconds)** sets the time; **Keep trains
  moving by passing through (beta)** turns it off.
- **Trains follow each other through junctions.** A train no longer waits before a junction for a train ahead of it
  going the same way to be all the way through; it follows it in at a safe distance, as long as that train is moving
  and is sure to clear the junction.
- **Trains take the gaps at junctions.** A fast train now holds a switch or crossing only from shortly before it
  would have to brake for it, instead of up to its braking distance, length and lookahead ahead. Trains crossing or
  turning in can use a gap their plan found between two trains.
- A train passing through keeps its distance behind a moving train ahead and only passes standing ones.

## 3.0.1 (beta)

- **New setting: Unjam when the world loads** (off by default). Runs `/at unjam` once each time the save loads: for a
  minute, every train that is held up drives on through the trains in its way. Meant for a save that was left in a
  jam, for example on a server that restarts on a schedule.

## 3.0.0 (beta)

- **New: one rule decides where a train that can't get on may wait, replacing several older rules.** A train
  whose way is blocked now never waits where a train it is waiting for would have to pass. That is also true of a
  train it waits for indirectly, through others. Before, such a train often stayed in the platform it had just left,
  even when that platform was the next stop of the train blocking it. Neither could then move: on one server two
  trains on the same loop each stood in the other's station for 20 minutes and held up 13 more. Most deadlocks on
  that server began this way.
- **Changed: a blocked train drives on as far as it safely can** and waits there, as a train would at a chain signal,
  instead of staying where it stopped. It pulls out of a platform another train needs.
- **Log:** when trains are deadlocked because the track gives them nowhere to step aside (for example two trains
  facing each other on a single track with no passing place), the log now says "LAYOUT DEADLOCK" and names the
  tracks each one stands on, so you know where a siding or passing loop would help.

## 2.2.0 (beta)

- **Fixed: trains queuing for a busy station on a main line trapped the trains passing through.** A train that
  can't get into its station now waits where no train going elsewhere has to pass, for example before it turns
  onto the main line. Only when it is already on the main line does it wait there, as before. On the IB server two
  stations' queues, each standing on the other station's way out, locked 7 trains in a ring.

## 2.1.2 (beta)

- **Log:** the STOP BACK warning no longer fires when a train with two stops docks (its next stop is then the
  station it left, as it should be). The cause of trains standing past a station they had left was in Smart Trains
  (fixed in 0.58.2).

## 2.1.1

- **Log:** a train whose next stop turns back to the station it just left, and a train standing past the point
  where it can dock, are now reported ("STOP BACK", "PAST ITS DOCK"). Such trains stood inside stations for hours;
  these lines are to find out what changes their stop.
- **Log:** a train passing a train that stands idle in its way is no longer also reported as a deadlock.

## 2.1.0

- **Fixed: two trains entering a roundabout or busy junction from different sides could wait on each other for
  good.** Each had the first booking on a different part of the junction, and each waited for the other. Now only
  who is first at the junction's entry counts; inside it, a train goes when the way to where it clears the junction
  is free.
- **Trains that stand still in the way of others are now reported and passed.** A train that another mod drives but
  that stood still with no path or no plan held up every train behind it, and the jam safeguard didn't see it. It is
  now reported (IDLE in the log, with why it stands) and, with the safeguard on, the trains behind it pass through it.
- **Log:** every 5 minutes, each train that has stood 5 minutes or more outside a station gets a line saying why:
  self-driving, the game's own error, its timetable and next stop, its path and its plan.

## 2.0.0

- **Trains reserve only the stretch just ahead of them.** Until now each train booked its whole trip to its next
  station, often kilometres it would only reach minutes later, and every other train had to plan around all of it.
  On a busy network that left no room between bookings, and trains ended up waiting for each other's far-off
  bookings in circles. Now a train books only up to the next place where it can stand without blocking a junction or
  a train coming the other way on single track, as a path signal does, and plans the rest of its trip as it goes.
  This is how OpenTTD's path signals and Factorio's chain signals keep big networks moving. Trains still plan their
  timing ahead, slowing down to reach a junction just as it clears.

## 1.19.0

- **`/at unjam` now works for a set time.** For a minute (or `/at unjam <seconds>`, 10 to 600) every train passes
  through every other, and any train that is held up in that time drives on through what is in its way, also one
  that gets stuck during the minute. Trains that are moving keep their plans and their distance, also behind each
  other, so they stay spread out instead of bunching up.
- **Fixed: the jam safeguard could leave a train stopped inside a roundabout.** A train passing through a jam did so
  for a set distance and then stopped wherever it was, sometimes wrapped around a roundabout across every entry. It
  now passes on until it is clear of every switch and crossing.

## 1.18.0

- **Fixed: long standstills where trains waited behind trains that never moved.** A train held where it stood (a
  train in its way past the junction ahead, or right ahead of it) was still planned as if it would move on in a few
  seconds, and every train behind or across it planned on that. Whole chains of trains then waited for hours. Now a
  train that something physically holds is planned as standing where it is until it is free, so the others plan
  around it as it is, and a ring of such trains shows as a deadlock the safeguard clears.
- **New command `/at unjam`** (host or server admin): every train that is held up drives through the trains in its
  way for a train length at once, as the jam safeguard does after its wait. For clearing a jammed network by hand.

## 1.17.0

- **Trains no longer get stuck on junctions.** A train used to drive into a junction when the plan said the way on
  would be free by the time it got there: a docked train would have left, the train ahead would have moved on. When
  that didn't happen in time, it stopped on the switch or crossing and blocked the other line, which is how most
  jams at roundabouts and station throats started. Now a train drives into a junction (a switch, a crossing, or
  several close together) only when the way on to where its whole body is clear of it is free right then, as at a
  path signal; otherwise it waits before the junction. Trains following each other through a junction keep a little
  more distance there; on plain track nothing changes.

## 1.16.1

- **No chat message when a jam is passed through any more.** Admins got a chat line each time the deadlock safeguard
  let a train drive through a jam. It is still written to the log and to `Saved/AutoTrains/faults.log`, and the
  monitor (`/at monitor`) still counts jams passed through.
- **Log:** with Detailed log on, a train that searches for another route and finds none now says why: the train whose
  booking stopped the search furthest along, whether it hit its limit, and how many of the routes tried needed a wait
  where the train may not stand (on a junction, where another train is booked, on the way out of a train with no
  plan). This is to find why the first train of a jam sometimes doesn't take another way out.

## 1.16.0

- **No train stops on another train's way out any more.** When a train can't get a plan, it stands at the furthest
  spot it can reach that is clear of switches and crossings. That spot could be right where a docked or stuck train
  has to leave by, since such a train books nothing ahead of itself; the two then locked each other for good, and on
  the test server about 37 trains queued behind one such pair. Now a train only stands (waits, or stays after a
  failed plan) where it is in nobody's way: clear of junctions, no train booked there later, and not on the way out
  of a train that has no plan. A train already standing in such a way moves off it when it can.
- **The jam safeguard passes the right train.** A ring of waiting trains is now recognised by its trains rather than
  their names, and timed from when its longest-waiting member joined, so a ring whose members change (or which
  another mod renames) is still passed after 60 s. It lets the core of the jam drive through, a train whose way is
  taken by a standing train, instead of one queued behind it.
- **Log:** the minute summary counts plans that left a train standing on another's way because no other stop was in
  reach.

## 1.15.1

- **Fixed: the ride strip never showed.** It was placed off the left edge of the screen. It now sits at the top right
  while you ride a train Auto Trains drives.

## 1.15.0

- **Trains plan waits where they block nobody.** A moving train used to plan at most one stop on its way (1.9.0), so
  when it had stood once it could only find a way that never stopped again, and its plans failed far more often. It
  may now plan to wait again wherever its whole body stands clear of switches and crossings and no other train is
  booked on that track after it gets there. Elsewhere it still drives through, so waits can't sit in another train's
  way.
- **A moving train owns the track it can't stop short of, in its plan too.** The step that hands out track already
  gave a train what it can no longer stop before (1.10.0), but its plan could still fail on another train's planned
  slot there, and the failed plan then stopped it short with hard braking. Only a train standing there, holding it,
  committed to it or ahead the same way now counts.
- **New in the locomotive menu:** an Auto Trains card with the train's state, its speed and the speed its plan asks
  for, its next stop and arrival, and what it waits for, with **Show me** (your compass marker on the train in the
  way).
- **New while riding:** a small strip at the top right of the screen with the same.
- **New: `/at monitor`**, the traffic monitor: trains driving, waiting and docked, the planner's round time, jams
  passed through, and every train in trouble or waiting long, each with Show me.
- **Admins are told in chat** when the deadlock safeguard lets a train pass through a jam.
- **Settings:** the numbers are marked Advanced in the Mods menu, after the switches.
- **Log:** a moving train given a new stop too close to stop there at normal braking (its timetable changed while it
  drove) is counted on its own in the minute summary, not as a failed plan naming no train.
- For other mods: `ExternalGetStationQueue` and `ExternalGetTrackLoad` are gone (no mod used them).

## 1.14.0

- **Trimmed to the core.** Auto Trains is now safe interval planning for many trains, made to fit how Satisfactory's
  trains really move, and nothing else.
- **A train standing in a station no longer waits there for good.** A standing train sets off only once it can drive
  all the way to its stop without stopping again. On long routes through busy traffic its search used to run out of
  room before it found such a departure, so it gave up without naming the train in its way. Nothing could then
  resolve it, and it held up the trains behind it. Now the search heads for the goal first and tries one departure
  after another, each later than what held up the last. When none works, it names the train whose booking stopped
  its best try, and that train lets it go first.
- **Back: clearing deadlocks by passing through (beta), on by default.** It is a safeguard while the mod is in beta:
  trains that have waited for each other in a circle for a minute (setting) let one of them drive on through the
  others. Each time, the trains, where they stand and what their plans said are written to the log and to
  `faults.log`, so it can be reported and the cause fixed.
- **Removed settings:** Top speed and Acceleration (they changed the trains' own power), and Aggressive timing (its
  tighter braking is now always used). Stop distance (10 m), Normal braking (85%), Reroute minimum share (20%) and
  keep time (60 s), Route search when late (15 s) and while stuck (1 s), Track refresh (30 s), Deadlock wait (20 s),
  Slope lookahead (300 m), Hill help's most extra traction (4x) and stall time (4 s) are now fixed at those values.
- **More logging:** the planner's minute summary counts failed plans that named no train, and those that ran out of
  room.

## 1.13.3

- **More logging:** a train that can't get a plan for over a minute is reported in detail every minute: what holds
  it up, and who else is booked where it stands.

## 1.13.2

- **Reverted: the turning-loop handling (1.13.0, 1.13.1).** The station it was made for turned out not to be a
  closed turning loop, and no station on the test map was one, so it only cost planning time. Trains plan as in
  1.12.1.

## 1.13.1

- **More logging:** for each station trains head to, the log says whether it counts as a turning loop at the end of
  a single track, and if not, why.

## 1.13.0

- **Stations on a turning loop at the end of a single track.** Where trains reach a station over a single track, go
  round a loop through it and leave back over the same single track, a train heading in could meet one coming out
  and neither could move. Now a train going there keeps that single track for itself until it has come back out,
  and other trains wait before it, as they already did for dead-end stations.

## 1.12.1

- **Reverted: booking a train's way out of its station in advance (1.12.0).** On the test server it made many more
  plans fail and caused new standstills, and it didn't stop the one it was meant for. Trains plan as in 1.10.0 again.

## 1.12.0

- **Trains no longer meet head-on outside a station.** Where trains leave a station over the same single track
  others arrive on, a train used to book its way out only once it had docked. By then a train heading in could
  already be on that track, and neither could move again. Now a train's way out of the station, up to where the line
  first splits, is booked as soon as it heads there, and trains on their way in wait before the single track.
- **Reverted: where a train waits when it can't get through (1.11.0, 1.11.1).** It didn't fix the case above and
  made trains wait further back than needed.

## 1.11.1

- **Fixed: 1.11.0 held waiting trains back too far.** It kept a waiting train out of every spot any other train's plan
  passed through later, even plans that are redone around it. Trains then waited far back and blocked each other
  across the network. Now only a spot that a docked train leaves by, or that a train stands on, holds or is already
  committed to, counts.

## 1.11.0

- **A train that has to wait no longer waits in another train's way out.** When a train couldn't get all the way into
  its station yet (another train was docked there), Auto Trains let it drive up as far as it could and wait there.
  That spot could be the track the docked train leaves by, so neither train could ever move again. On the test server
  this stopped two trains outside the same station in three runs in a row. Now a waiting train drives only as far as
  the last spot no other train is planned to pass through later.

## 1.10.0

- **A train whose route changes at speed brakes like a train.** When another mod or a player gave a moving train a new
  destination, Auto Trains had no plan for the new route yet and let the train go no further, so it stopped from full
  speed within a few metres. On the test server one train stopped that way from 110 km/h inside a junction, nose to
  nose with another, and some 25 trains queued up behind them over the next half hour. Now the track a train can no
  longer stop short of is its own until it is planned, unless another train stands there, holds it or is booked there
  first.

## 1.9.0

- **Trains wait only where they stand.** A train used to drive off as soon as its plan let it and then wait on the
  way: behind the train ahead, before a busy crossing, outside a full station. When anything ran later than planned,
  those waits on the line locked into rings of trains waiting for each other. Now a train that stands waits where it
  is until it can drive all the way to its stop without stopping again (it may still slow down), and a train already
  moving gets one stop at most, where it first has to stand. A whole jam can no longer build up out on the line.
- **Removed: passing through deadlocks.** Trains stuck waiting for each other in a circle used to drive through each
  other after a minute. With 1.8.0 a train that can't get a plan goes first in the next round and a stopped train
  without a full plan stays where it is, so such circles no longer form in the first place; and when one did, letting
  one train through rarely cleared it (it formed again from the waits that were left). The **Clear deadlocks by
  passing through**, **Pass through a deadlock after**, **Deadlock pass-through distance** and **time limit** settings
  are gone. Deadlocks are still found and logged, and STUCK and BLOCKED reports still go to `faults.log`.
- Trains that touch still pass through each other instead of derailing (**Trains pass through each other**).

## 1.8.0

- **Fixed: gridlocks that grew instead of clearing.** When a train found no way only because another train was
  planned before it, Auto Trains was meant to plan it first and try again. That retry had a time limit shorter than
  one planning round on bigger networks, so it almost never ran (a 40-train server: 2,319 of 2,569 times not at all).
  The train kept losing its turn, stood for good, and the trains around it planned around it until a whole area
  locked up. Now the train is simply planned first from the next round on (well under a second later), with no
  limit. The **Planning retries** setting is gone.
- **A standing train with no way to its goal stays where it is.** It used to drive on as far as its plan reached and
  stop there for good, often onto track other trains needed next, so one stuck train pulled the trains around it
  into the jam. Now it waits where it stands (in its station, or wherever it stopped) until a way opens. It only
  moves first when it stands on a switch or crossing, to get clear of it.

## 1.7.6

- **For game 1.2.5.1** (the update of 18 November 2026). That update changed how the game stores train stations and
  platforms, so the previous version read the wrong data on it and crashed the game when a world loaded (GitHub issue
  2). Needs SML 3.12.1, which also fixes the crash when joining a multiplayer game on 1.2.5.1.

## 1.7.5

- **Fixed: a deadlock behind a train that couldn't move on.** A train stopped a few metres short of the spot its plan
  waited at, with no time to move on, didn't count as stuck. The trains queued behind it then planned as if they
  could move up and leave the track under their tails, so other trains drove onto a crossing counting on that track
  coming free, and the queues locked each other for good. Now no plan takes a train past where a train ahead that
  stands for good still gets to; it may still turn off at a switch before it.

## 1.7.4

- For other mods: `ExternalEstimateTravelSeconds` without a train (or with one Auto Trains doesn't know) timed the
  drive at 18 km/h, about 4.5 times too long. It now uses the median speeds of the trains Auto Trains knows, or
  120 km/h when it knows none.

## 1.7.3

- **Fixed: a stuck train named the wrong train as the one it waits for.** When several trains' bookings kept a train
  from moving on, the last one checked was named, even when another one never leaves (a parked train in the way). The
  BLOCKED and STUCK reports then named a different, often far-away train every minute, and deadlocks through such a
  train could go unseen. Now the train in the way for good is named first, else the one in the way longest.

## 1.7.2

- **Fixed: trains stuck for good behind a parked train they could have gone round.** A train standing close behind
  a parked train (or one that will never move on) was taken as held there for good: it got no departure time and no
  longer looked for another route, even with a switch between them where it could turn off, e.g. onto a main line
  past a station whose platform a parked train hangs out of. Seen on a server: a queue of trains for one factory
  stood behind such a switch for 25 minutes. It now only counts as held when there is no such switch, so it looks
  for another route and takes it.
- Detailed log: a stuck train's route search that finds nothing is logged (at most every 30 s per train).

## 1.7.1

- **Fixed: on a dedicated server, the Mods menu settings did nothing.** Each player's Mods menu only changed their
  own copy, which the server never read, so top speed, acceleration and every other setting stayed at the server's
  values. A change a server admin makes in their Mods menu is now sent to the server about two seconds after the last
  change; the server saves it, uses it within a second, and tells everyone in chat. A player who isn't an admin is
  told the server keeps its own settings. The Mods menu still shows your own copy; `/at settings` shows the server's.

## 1.7.0

- **Trains never wait with any part of them on a switch or crossing.** They wait before the junction instead. Until
  now a short wait there was allowed (the "Longest wait across a junction" setting, 5 s), but planned waits often
  last longer than planned, and a train standing on a junction holds up the other line; in a busy cluster of crossings
  that closed into rings of trains waiting for each other. On the test server, with the same save, 1.6.4-1.6.9 at
  5 s jammed in 5 of 7 runs (down to 520-1059 km driven in 25 min, 200-600 train-minutes waiting) and 1.6.9 at 0 s
  in neither of 2 (1231 and 1155 km, 30 and 99 train-minutes).
- Removed: the "Longest wait across a junction" setting.

## 1.6.9

- **Fixed: some deadlocks weren't seen as deadlocks**, so trains stood in them for many minutes ("STUCK" with no
  train to wait for). A train whose plan found no way on said it waited for nobody when the planner knew which train
  held it up. It now names that train (and keeps naming it while its plan keeps failing), so the cycle shows and is
  handled like any deadlock.

## 1.6.8

- Log only: the planner's WAIT dump of a long-waiting train also lists the bookings where its plan finds no way on,
  when that is another place than where it stands waiting. No change to how trains drive.

## 1.6.7

- Log only: a plan that finds no way to its goal without a train in the way now says why: the train may not move off,
  its route runs past what the planner knows of the network, the search hit its limit, or from which route step no
  move was possible. No change to how trains drive.

## 1.6.6

- **Fixed: a train whose route goes over the same crossing, switch or track twice** (a loop that crosses itself)
  was given its way there by the time of the second pass instead of the first, so it could wait for nothing or be
  given the crossing too early. Each place now goes by its next pass along the route.

## 1.6.5

- Log only: the planner's CHECK FAILED warning no longer reports a train it follows through a switch or crossing
  (one ahead of it on its route, which it may follow through there); what is left is a real double hold. No change
  to how trains drive.

## 1.6.4

- Log only: the planner's CHECK FAILED warning also says, for both trains, whether each is on the place, holds it
  from what it was given ahead, and how fast it goes. No change to how trains drive.

## 1.6.3

- **Fixed: a train queueing behind a standing one could be planned to stop on a crossing or switch**, blocking the
  other line for minutes (1.6.0-1.6.2). Plans now stop it short of them, as following a train always did.

## 1.6.2

- **Fixed: 1.6.1 still braked hard too often.** A train following a moving train on the same track was planned to
  wait for it at track ends, using a guess of when the leader would be gone that kept changing; it now just follows
  it, as before 1.6.0. Only a train standing on the track ahead (a queue at a station) is planned around.

## 1.6.1

- **Fixed: 1.6.0 made trains brake hard far more often.** Its new check of track a train already owns could find
  no way on for a train at speed, so the train was told to stop where it was. A train may now always go on into
  track it owns; the only thing checked there is that it leaves after a train ahead of it on the same track.

## 1.6.0

- **Plans no longer pass a train ahead on the same track.** A train following another could share the track behind
  it, but its plan didn't see the leader there, so it planned to be through and gone before the leader had left. Its
  arrival times were too early, which also misled SmartTrains' timing. Plans now check track a train already owns
  the same way as any other, and can stop a train right behind a standing one (a queue at a station) instead of only
  at the end of a track.
- The planner's CHECK FAILED warning uses the same rule as the plans, so it no longer reports bookings that don't
  overlap.

## 1.5.1

- Log only: the planner's CHECK FAILED warning now also gives both trains' times on the place, whether they go the same
  way, the other train's booking state and whether this train's plan failed, to find out what sets it off. No
  change to how trains drive.

## 1.5.0

- **One rule for who owns a switch, crossing or track.** The planner and the step that hands trains their way ahead
  used to decide this by two sets of rules that could disagree; several earlier fixes patched the places where they
  did. Both now go by ownership: a train owns what it stands on and what it was given ahead, nobody else is given
  that, and among trains that don't own a place the plan's order decides. A moving train keeps everything it was
  given; a standing one may still give it up. Plans now match what trains are actually allowed to do, so there are
  fewer waits planned to end "in a few seconds" that don't, and no train is planned across track another already has.
- Removed with it: counting track a train doesn't own as taken because it is within its braking distance (its speed is
  capped so it stops within what it owns), and the planning-order change that made up for that.
- **One report for waits that don't clear by themselves.** Deadlocks, trains stuck with nothing to wait for and trains
  waiting for a parked train are found by one walk along who waits for whom. The log names the train waited for at
  the moment it is decided, so wait lines no longer show "?" where a train was known.
- Internal: one test of which train is ahead on a line, and one shortest-way search, each used everywhere.

## 1.4.18

- **Fixed: a train stuck behind one that stands for good made other trains wait for nothing.** A train standing close
  behind a train that won't move (parked, or with no way on) was still planned as if it could drive up to the end of
  that train's track, so its tail looked about to clear the switch behind it. Trains waiting for that switch planned
  to go "in 5 s" for hours and, waiting for each other through it, showed up as a deadlock that never got passed
  through. Such a train is now planned as standing where it is, so the others see the switch stays taken.
- **Waits for a train nobody drives are reported.** A train held up for the deadlock wait time by a train that isn't
  self-driving (parked, or driven by hand) is logged once as BLOCKED, with the trains waiting behind it, and written
  to faults.log. `ExternalGetTroubledTrains` lists it as "Blocked". Before, such a chain was never reported.
- The log names the train a held-up train waits for in more cases: the train standing for good in its goal station,
  or the one it stands right behind, instead of "?".

## 1.4.17

- **A train sent to a depot spot stops right at it,** with its front at the depot signal as at any signal (1.4.16:
  a metre short). At a switch it still stops just clear of the switch.

## 1.4.16

- **A train sent to a depot spot stops at it.** A train sent with `ExternalDriveTo` (SmartTrains' depot signals)
  stopped the general stop distance (10 m by default) short of its goal. It now stops with its front a metre short of
  it, or just clear of the switch when the goal is at one. Other stops keep the stop distance.

## 1.4.15

- **For other mods: drive a train to a spot that isn't a station.** `ExternalDriveTo` sends a self-driving train to a
  track end (a depot siding, before a signal) and plans and drives it there like any other leg, around the other
  trains; it then stands there. `ExternalGetDriveState` says whether it is under way, there, or has no way, and
  `ExternalCancelDrive` ends it. SmartTrains uses this to park idle trains. Before, a train sent to such a spot
  without a timetable was not driven by Auto Trains at all and mostly stood on the main line, holding up others.

## 1.4.14

- **Fewer "can't stop short" conflicts.** A train that can no longer stop short of a switch, crossing or track that a
  train planned before it has booked at the same time now goes before that train, and the turn is planned again, the
  way a train whose plan fails on such a booking already did. On the IB save these came just after the other train's
  timetable changed and it was planned again ahead of a train already committed to its way.
- **Fixed: a fast train's crossing could look free under its own body.** A car reaching over the end of a short track
  behind the front (past a switch, with no car centred on it) didn't count as standing on that track's crossing zones,
  so for a moment the train neither held nor stood on the crossing, and the next car "came onto" it. The tracks the
  front just left now count too.

- **Fixed: a train waiting where its plan waits could stop with its nose on a crossing.** When the plan's waiting
  place was right at the start of a crossing zone the train wasn't given (on its track or just past the joint), it
  stopped exactly there, and the last centimetres of braking put it onto the crossing. It now stops the stop distance
  short of such a zone, as it already did before a crossing it can't have.

## 1.4.13

- **Fixed: a train whose timetable changed while driving was stopped dead from full speed.** When a timetable is
  rewritten (SmartTrains does this when it gives a moving train a new job), the game drops the train's path and finds a
  new one a moment later. In that moment Auto Trains saw no track ahead and stopped the train almost at once, from
  110-125 km/h in the IB save's test runs (about one train every two minutes). It now keeps the room the train had,
  less what it drives, for up to 2 s until the new path is there, and once it is, lets the train drive on along the
  track it already holds even where the new path leaves its old route. With the detailed log on, a fast train left
  with no room ahead is logged with the reason.

- **Trains with the same name are told apart in the log.** Trains sharing a name (every train nobody named is
  "Train") get the end of their actor name, as in `Train #5678`. The number is kept in the save, and SmartTrains 0.9.4
  uses the same one.

## 1.4.12

- **For other mods: how busy the way into a station is.** Mods such as SmartTrains can now ask Auto Trains how much
  of the next while the switches and crossings near a station are booked, which trains hold those bookings and how long
  trains held up there have waited. Nothing changes in how trains drive.

## 1.4.11

- **Fixed: two trains waiting at the same switch could take turns starting for a minute or more.** The planner lets
  a train keep a switch it already holds, but the step that gives trains their way ahead every quarter second gave
  the switch to whichever train was booked to enter it sooner. With two trains standing at a merge (two platforms
  side by side, say) the switch went back and forth every second, and neither got going. A train now keeps what it
  holds there too, unless the other train can't stop any more or is ahead of it on the same line.

## 1.4.10

- When a train finds no path because of signals, the log now also says the station may face the wrong way. A
  backwards station looks the same to the game as a one-way signal in the way: the only way to arrive facing the
  station's direction runs against a signal that is itself correct.

## 1.4.9

- **Find what the log names:** `/at where` tells you where you are, in the log's metres. `/at where <place>` says how
  far and which way a place is (e.g. `320 m north-east, 15 m above you; 35 degrees to your right`) and puts your
  marker on it, shown on the compass. A place is `x y z`, a name from the log such as a signal, or a train.
  `/at where clear` removes the marker. Anyone can use it.
- `/at tp <place>` moves you there, and `/at tp back` returns you. Host or server admin only.

## 1.4.8

- **Fixed: a train stopped part way up a steep climb could stay there for good.** The planner counted on the hill help
  only for the first metre of a start, so from the middle of a climb steeper than the train's own traction it found
  no way on. While the train has hill help, or stands on such a climb, it now plans the whole way with it.
- **Fixed: taking over a train by hand on a climb took its hill help away.** The help now stays until the train is over
  the climb, also when a player drives it, so it doesn't roll back.
- When a train finds no path because of signals, the log now names each signal it would have to pass from behind,
  with its track and position, so you can turn or remove it. The game only blocks paths by a signal's direction: a
  track end with a signal facing against the train and none facing its way.

## 1.4.7

- **Fixed: two trains side by side before a merge could block each other for good.** A train standing short of a
  switch counted as unable to stop before it whenever it had been given the track behind it, so it kept the switch
  while waiting for the other train, which waited for it.
- **Fixed: passing through a deadlock could strand a train.** All trains in the deadlock passed through at once, so at
  a merge both ran for the same switch; it can only be set for one, and the other went down the wrong branch and stood
  there for good. Now one train passes through at a time, preferring one whose way is actually clear.
- The log describes a deadlock in more detail when it starts.

## 1.4.6

- **Fixed: a train stopped on a switch could block it forever (for real this time).** 1.4.5 didn't fix this: the
  jam it was meant for came back right after the server restarted. A train whose way ahead was blocked counted only
  the track it stood on as its own, not the switch its nose had stopped on, so trains on the other branch kept being
  sent through that switch, where they then waited for it. A held-up train now keeps everything it can't get off: the
  switch it has stopped on, and what it is too close to stop before.
- **Removed: 1.4.4's track reservations for trains coming the other way.** They never took effect, because of the
  same fault, so nothing changes in how trains drive.

## 1.4.5

- **Fixed: a train that stopped on a switch could block it forever.** When a train had to brake hard and came to a
  stop on a switch, short of the track it was waiting for, the planner still counted it as waiting before the switch
  and let a train on the other branch go through first. That train couldn't get past it, so both stood still for
  good and the queue behind them grew. A train that stands on a switch now keeps it until it has driven on. A train
  standing near a switch without being on it can still wait there, as in 1.4.4.

## 1.4.4

- **Fixed: trains meeting head-on on single track.** Where a pair of one-way tracks narrows to one track used both
  ways, a train coming the other way could drive in while a train was about to come through, whenever that train's
  plan had just failed (for instance because a third train stood in its way further on). Both then stood face to face
  until the deadlock rescue let them pass through each other. A train whose plan fails now keeps the next kilometre
  of its route reserved against trains the other way, unless one of them is in there already. Trains going its way
  can still follow it.
- **Fixed: a train standing close to a switch counted as being on it.** Where branches meet at a shallow angle, the
  tracks run close together for a while before the switch, and a train standing there counted as already on the
  switch. Two trains standing on different branches, such as push-pull trains docked at platforms near the switch,
  then each waited for the other. A train standing short of the switch can now wait there while the other goes
  through first.

## 1.4.3

- **Fixed: two trains could wait on each other forever without the deadlock rescue stepping in.** One of them was
  let go and held up again many times a second without ever moving off, and each moment it was let go counted as
  the end of its wait, so it never looked stuck. Seen with two push-pull trains sharing a switch, standing for over
  15 minutes. A wait now only ends once the train actually moves off or is let go for 3 seconds, so such a pair is
  passed through like any other deadlock.

## 1.4.2

- **A train queueing behind another one no longer stops on a switch or crossing.** It stopped right behind the train
  ahead, wherever that was, so a queue into a busy station could stand across a junction, hold up the line that
  crosses it and tie itself into a deadlock. Now it waits before the junction until there's room for it past it. A
  train already too close to stop before the junction goes on as before.

## 1.4.1

- **Fixed: trains queueing for a station where a train stays longer than expected could block its way out.** A train
  still docked after its expected stay counted as leaving within a second, again and again. A train waiting for that
  station moved up onto the junction in front of it for what looked like a short wait, and when the docked train
  finally left, its way out was blocked. Trains whose route passed through that station also never took a way around
  it. A train that has overstayed now counts as staying as long again as it has overstayed (up to 10 minutes), so
  others wait before the junction or take another route.
- **No more hill help for trains that are only held up**, unless they're on a climb too steep for them. A train waiting
  for another one (in a deadlock, say, or creeping up to its stop in a queue) counted as standing though told to go,
  got up to 4 times its traction and was reported as STALLED. A train braking with its throttle shut that isn't held
  up is still reported, but no longer gets more traction, which can't move it.
- The Detailed log telemetry file names each train by a unique id as well, so trains with the same name are told
  apart, and commas in train names no longer break its columns.

## 1.4.0

- **Change settings on a dedicated server from in game:** `/at settings` lists the server's Auto Trains settings, and
  `/at set <setting> <value>` changes one, e.g. `/at set DetailedLog on`. Changing them is for the host or a server
  admin, like the other `/at` commands that change something. Before, a dedicated server's settings could only be
  changed in its config file: your own Mods menu doesn't reach the server.
- A player signed in to a dedicated server with its admin password now always counts as a server admin for `/at`.
- Refused `/at` commands are logged with the player's name.

**Good to know**

- Everyone in a multiplayer session needs Auto Trains 1.4.0.

## 1.3.10

- New setting: **Detailed log**, off by default. FactoryGame.log now keeps to what matters: deadlocks, stuck,
  stalled and lost trains, hill help, reroutes and the planner's summaries. With Detailed log on it also gets what
  each train waits for, its station stays and next legs, how it speeds up and brakes, and every plan that finds no
  way, and every train's speed and control is recorded to a CSV file. Turn it on to report a problem.
- `/at log on|off` is gone: the Detailed log setting replaces it.

## 1.3.9

- **Fixed: a train could run into the tail of another one at a merge.** A train that is ahead on the same route can be
  followed closely through a switch or crossing. When its front was already past the merge but its tail was still on
  the other branch, the train behind was let in anyway and ran into that tail. Now it waits until none of the other
  train is on that switch or crossing off its own route.
- **Trains no longer wait across a junction.** A train queueing for a station, or for anything else, could stop with its
  tail across the switch or crossing of the other line, so trains coming the other way had to wait for it as well,
  which could end in a deadlock. Now it waits before the junction instead.
- **Better stay estimates for "fully load/unload" stops with a time.** With "or", a train stays at most that long; with
  "and", at least that long. Before, the time was left out, so trains that waited the whole time made others plan
  with a far too short stay.
- **Fixed: two trains facing each other on a single track could wait for good.** Each one's plan found no way past the other without naming it, so the deadlock was never found and never passed through. A train held up with no train named now waits for the first train standing in its way, so such a pair counts as a deadlock.
- Fewer false "stands though told to go" reports and less needless hill help: a train standing right at the point it
  has to stop at no longer counts.
- Other mods can now ask Auto Trains what a train waits for, when it will arrive, how long a trip takes, which trains
  queue for a station and which trains are in trouble (see Docs/API.md in the source).
- New setting: **Longest wait across a junction**.

## 1.3.8

- **Fixed: a train stopped on a climb could hold up the network for good.** Hill help only came on when the slope alone
  was too much for the train, so a train that lost its speed on a slightly gentler part of a climb could stand there
  for hours with the way ahead clear, and the trains behind it queued up with no warning. A train that stands while it
  is told to go now gets more and more traction, on any slope, until it moves. If it still stands at the full hill
  help, the log and faults.log say so, with what its driver and brakes are doing.
- **Fixed: a train could take the wrong branch at a switch and run onto a track the wrong way.** The game won't set a
  switch while any other train is within 12 m of it, and a train that gets there anyway just follows the switch as it
  stands. That could put it off its route, sometimes facing a signal from behind with no way on, holding up every train
  behind it. The mod now sets the switches just ahead of a train itself, unless another train still has to go through
  the same switch first.
- A self-driving train that loses its path is now reported in the log and faults.log. It used to stand there with no
  warning.
- New setting: **Hill help: stall time**.

## 1.3.7

- **Fixed: trains braking hard where 1.3.6 had them stop for their plan.** 1.3.6 made a train stop at every wait its
  plan had on the track ahead, also waits a plan made a moment earlier had put too close to stop for, so some trains
  braked hard from full speed, and two trains could end up planned to wait for each other until one found another
  way. Trains keep going as before 1.3.6; the crossings past such a wait are now checked before a train is given
  them, which was the real fault behind the crossing given to two trains.
- No more false crossing warnings in the log right after loading a save.

## 1.3.6

- **Fixed: a train stopping for good just past a crossing**, which could hold up the whole network. A train that
  rolled over a crossing while braking was then refused that crossing, which was already behind it. Trains also stop
  holding a crossing as soon as they have cleared it, rather than when they leave that piece of track.
- **Stuck trains show up in the log.** A train held up for longer than the deadlock threshold with no train to wait
  for is logged as STUCK (also in faults.log), with the trains waiting behind it, and shows the game's long-wait
  warning like a deadlocked train.
- **Fixed: a train waiting for the train behind it at a crossing.** Where a crossing lay just ahead of a train on the
  track it was on, the train following it could be given the crossing first, and both then stood still until the
  deadlock was passed through. The train in front now always gets it first.
- **Fixed: a train's rear cars not always keeping a crossing to themselves.** A car reaching past the end of the
  track it was on didn't count as standing on a crossing just beyond that end, so a long train's rear could briefly
  leave a crossing it was still driving over free for another train.
- **Fixed: trains braking hard at full speed where their plan had them wait.** A train with room enough to stop on
  the track where its plan waited was given that whole track, and the crossings on it past the wait, which nobody had
  checked. It then drove up to the wait at full speed and had to brake hard, or held a crossing another train had too.
  The grant now ends at the wait.
- **More detail in the log for crossing warnings**: a train coming onto a crossing it wasn't given is logged, and
  crossing warnings name where each train is, what it holds and what is booked there.

## 1.3.5

- **Fixed: trains queued for a crossing holding each other up.** A train waiting behind another on the way to a
  crossing could be given the crossing first, and the train in front then waited for it for good. Crossings now
  follow the same rule as track and switches: a train behind on the same line only gets a crossing after the one in
  front of it.

## 1.3.4

- **Crossings book only the crossing itself.** Where two tracks cross, only the stretch where they come within the
  track clearance counts, not both whole track pieces. Trains on a double roundabout's outer ring and trains crossing
  over to the inner ring can now use the junction at the same time, and only meet in time at the crossing point.
- **Trains wait right before a crossing** instead of before the whole junction: a train can stop partway along a
  track, just short of the crossing it has to wait for.
- **Fixed: trains planned a long stay at stations without freight platforms.** The game lets a train leave such a
  station almost at once, but the planner expected the usual 15-30 s and kept the track booked for it, so other
  trains (push-pull pairs in particular) waited for a train that had already left. Stations without freight or fluid
  platforms now count as no stay, or as long as the train was last seen staying there.
- **Fixed: trains stalling for good on steep climbs.** A heavy train held up halfway up a ramp steeper than its
  locomotives can start on rolled back and forth at full throttle forever, and every train behind it waited for it
  (it never counted as a deadlock, since it was trying to move). Now:
  - trains are planned with what their locomotives can really climb: they don't plan to wait on such a climb, and a
    train that is held up before one waits at its foot until its way to the top is clear;
  - a train that stalls on a climb anyway gets extra traction until it is over the steep part (new settings **Help
    stalled trains up hills**, on by default, and **Hill help: most extra traction (x)**, 4 by default).

## 1.3.3

- **Fixed: push-pull trains at dead-end stations meeting head-on on single track.** A train stopping at a station
  with no way on past it holds the track back to the last switch until it has backed out past that switch, so other
  trains heading in wait at the passing place instead of driving onto the single track in front of it. This replaces
  1.3.2's booking of every train's next leg, which didn't prevent it and made bookings flip back and forth every
  planning round.
- **Fixed: trains crawling at walking pace before switches** (often right before a straight). A train held up ahead
  no longer creeps along to arrive just as its way clears; it drives to where its plan waits, stops, and leaves on
  time. Planning also takes half the time it did in 1.3.2.
- **Trains slip past each other much closer to switches.** A switch's branches now only block each other until they
  are 3 m apart (was 5.5 m, and at least 20 m along every track), and trains no longer stop at least 25 m before a
  switch. New setting **Track clearance (m)** to set how close trains may pass.
- **A train that is in another's way finds another route** even when it already has track granted to its goal, so
  in a passing section it takes the free track instead of waiting on the one the other train needs.
- **A train with no way on never stops on a switch:** it waits where it is clear of every switch instead.
- **Fixed: a train standing just before a switch couldn't change which branch it takes**, so a push-pull train
  leaving a station kept heading for the track the oncoming train waited on instead of taking the free one.
- **New settings:** route search interval, route search when late, route search while stuck, track refresh, the
  deadlock wait and pass-through distance and time limit, plan search limit and slope lookahead (all at the values
  used so far).

## 1.3.2

- **Fixed: push-pull trains on single track waiting for each other forever.** A train heading for a station now also
  books its next leg after the stay: on to its next stop, the way it will leave (backwards for a push-pull train if
  that is shorter). Other trains plan around that departure, so none drives onto the single track a train has to
  turn back over; they wait at the passing place instead.
- **Fixed: jams where a train waited without naming the train in its way**, which left the deadlock detection and the
  planning order unable to free it.
- **Fixed: sudden hard stops when a plan briefly failed.** A train whose plan found no way for a moment lost the track
  just ahead that it had already been given, and was stopped on the spot even at full speed. It now keeps track it
  holds; only a train standing there or holding it stops it.
- **Fixed: trains running past their stop under forced braking** downhill or while their brakes were still building
  up. Forced braking now counts what the train actually slowed by itself, not what its brakes should manage.
- **Acceleration per train, per speed and per load:** a train's pulling power is learned at each speed as a force, so
  a loaded train plans slower acceleration than the same train empty, and speeds it hasn't driven yet follow its
  locomotives' traction curves (strong at low speed, fading towards top speed). More locomotives or fewer cars plan
  faster acceleration from the start.
- **Slopes over the whole train:** the slope a train brakes and accelerates on is taken over its whole length, from
  its rear car to its front car, so a long train cresting a hill or entering a dip is planned as gravity really pulls
  on it.

## 1.3.1

- **Station stays known from the timetable:** a stop set to load or unload once takes the freight platforms' fixed
  transfer time when there is cargo to move, and the stop's set duration when there isn't, so a docked train's
  departure is known as soon as its platforms start (or don't). Only stops set to fully load or unload, which take
  as long as the cargo does, still go by the train's last stay there; the Station stay estimate setting now only
  applies to those.
- **Slopes:** each train's measured braking and acceleration now leave out the slope it was on, and plans, stopping
  distances and the game's stop point add the slope of the track ahead, so trains stop where planned downhill and
  aren't held back uphill.
- Removed the `/at session` chat command.

## 1.3.0

- **One planner for route, speed and waits (multi-train safe-interval planning):** each train's plan now comes out of
  one search over the free time windows of every track and switch, with the train's own acceleration and braking and
  its whole length, planned in turn around the trains before it. A train can slow down to reach a crossing just as it
  clears instead of stopping, and only plans to stand where its body holds nobody up. This replaces the old timetable
  pass with its corrections ("no plan after 32 waits" is gone) and the separate route search, so the route a search
  finds is exactly the plan the train then drives.
- **Planning runs on worker threads:** the whole planning round runs off the game thread, with route searches side by
  side, so planning no longer costs frame time.
- **Straights planned as one stretch:** speed and stops are only decided at switches, crossings, platforms and
  one-way signals, so planning has far less to look at on lines built from many short pieces; trains on a straight
  simply queue one behind the other.
- **A train that finds no way goes first:** when a train's plan fails because a train planned before it is in the
  way, it is planned before that train for the rest of its trip and the round is planned again (new setting Planning
  retries, 3 by default). A train is never put before one ahead of it on the same line.
- **Fixed: trains slowing for each other at junctions.** A train standing over a switch held every branch of it, so
  an unused branch crossing the other line (a crossover) held up trains there.
- **Fixed: tracks that only run close counted as crossing.** Two tracks count as crossing only where their centre
  lines come within 5.5 m, not wherever the game sees their outlines overlap (curves a foundation apart).

## 1.2.0

- **Fixed: deadlocks on track used both ways and where two lines cross twice close together.** A train that has
  started into such a stretch can't give way until it is through, so every train now keeps clear of its plan up to
  the next place it can stand without holding anyone up, whatever the planning order. This also stops the sudden hard
  stops in front of level crossings when the other train hadn't cleared them yet.
- **Signals set direction:** rerouting keeps the game's one-way rule, so no train is sent past a signal from behind.
  Place a block signal facing the way trains should go to keep them on the right side of a double track or to make a
  link one-way. Signals still never stop trains.
- The log no longer fills with check warnings while trains pass through a deadlock.

## 1.1.1

- **Fixed: two trains with their fronts on the same track each took the other to be ahead** and waited for it, a
  deadlock. Only the one nearer the track's end is ahead now.
- **Fixed: trains crawling or waiting with a clear way ahead.** Two trains could each plan to wait for the other, and
  the waits kept slipping later, so both crept along for a minute or more. Trains now plan in a fixed order (one ahead
  on another's route first, else whichever set off first); each plans around the trains before it and only around
  what later ones stand on or are already driving onto, so the plans always fit together.

## 1.1.0

- **Timetables by safe-interval search (SIPP):** each train's waits are now found by one search over the free time
  windows at every place along its route it could stand, with its whole length clear of other trains' bookings. Waits
  land where they cost least, and a train no longer waits for a train that is still far away when it could have
  gone through first.
- A train is given track up to the place its plan waits and no further, so it never stands where others are booked.
- **Deadlocks cleared by passing through (beta, on by default):** trains deadlocked for longer than a set time (60 s)
  drive on through each other until they're clear of the jam; each case is written to
  `FactoryGame/Saved/AutoTrains/faults.log`.
- New settings: Update interval, Clear deadlocks by passing through, Pass through a deadlock after.

## 1.0.0

First release.

- **Train traffic without block or path signals.** Every self-driving train books the tracks and switches on its way
  as time slots around the other trains, and slows down, waits or goes so no two trains ever need the same track at
  the same time. Existing signals are ignored while traffic control is on.
- **A train moves only onto track that is its turn and that nobody else holds,** and only stops where it leaves the
  crossings and switches other trains are booked on free. It's given enough track ahead to reach its cruising speed.
- **Going first:** a train may go through a crossing or switch ahead of a train still far enough away to stop, when
  it's clear before that train arrives.
- **Following** through junctions and roundabouts the same way, keeping enough distance to stop behind the train
  ahead; trains on one line never overtake each other in their plans.
- **Fastest-route search** through everyone's bookings: trains take another route, even a longer one, when it gets
  them there clearly sooner.
- **Docked trains' departures are booked ahead,** from how long each train stayed at that station last time and the
  next stop in its timetable, so nobody queues in the way it needs to leave.
- **Deadlocks shown:** trains waiting for each other in a circle get the game's warning over them.
- **Braking and acceleration learned per train,** per speed band and allowing for cargo, so plans use what the train
  really manages.
- **Trains pass through each other** instead of crashing (setting, on by default).
- **Forced braking:** a train that can't stop in time with its own brakes is stopped anyway, at the point it must
  stop.
- Mods menu settings: Traffic control, Congestion rerouting, Trains pass through each other, Aggressive timing,
  Safety margin, Top speed, Acceleration, and for fine-tuning: rerouting thresholds, lookahead, stop distance, normal
  braking and the station stay estimate.
- `/at removesignals confirm` dismantles every block and path signal in the world.
- Works with DynamicTimeTable and Freight Car Control.

**Good to know**

- Back up your save before trying it. Uninstalling gives trains back to the game's signals; if you removed your
  signals, place them again first.
- Remove DynamicTrainRoutes and other mods that set train routes.
