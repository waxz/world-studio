# Checking a bill of materials against its assembly STEP

A standard way to answer, for any CAD assembly: does the bill of materials (BOM) list what the assembly is made of, in the right
numbers, and does each made part have a file to order it from? The tool is `worldstudio/bom_check.py`; a worked example on both
reBot B601 arms is in [bom-check-rebot/](bom-check-rebot/README.md).

## What you need

| Input | Notes |
|---|---|
| The assembly STEP | the whole product as one STEP with its parts named (AP214/AP242 from any CAD). Read with OpenCASCADE (`cadload`/`step_parts`): about 30 to 70 s for 250 to 350 parts, cached after the first time |
| The BOM | Markdown tables (a hardware README) or CSV. A table counts when it has a quantity column and a name, file or specification column; its section is the heading above it |
| The part files (optional) | the folder of made parts' STEP files (`--parts-dir`): each made row's file is looked for |
| A rules file (optional, YAML) | the decisions the tool cannot make, written once per project: see step 4 |

## In the studio

The Design tab's **CAD model** card holds the CAD file, its parts, an exploded view, the robot made from it and this BOM check, all
in the studio's one 3D view: see [From a CAD model to a moving robot](cad-to-robot.md). Its **4 · BOM check** tab runs this check on
the card's STEP file (a BOM in Markdown or CSV near it, the rules); a run's **Show in 3D** chooses and isolates the parts of the rows
that differ and the parts the BOM does not list; **Report** opens the report. The exploded page (`--html`) is for the command line:
the studio no longer opens it.

Runs are kept in the workspace's `design/bom/RUN/` (report, JSON, page, joints, model). A URDF built from a run counts as that run's
model: with it as the CAD file, the Joints and Simulation tabs still work.

### Step by step

0. Once: the folder that holds the assembly and its BOM, as a CAD folder (open **CAD folders** in the card, **Browse…**):
   ![browsing for a CAD folder](images/bom-check/0a-browse-cad-folder.png)
1. The **Design** tab: ![the Design tab](images/bom-check/1-design-tab.png)
2. The **CAD model** card: the STEP as the CAD file, **1 · Parts**: **Load all parts** (or the project's own CAD model, loaded by
   itself): ![the CAD model card](images/bom-check/2-cad-model-card.png)
3. **4 · BOM check**: the BOM and rules found near the STEP; **Run the BOM check** (a minute or two for a big assembly; the report
   seconds after): ![the BOM check tab](images/bom-check/3-bom-check-tab.png)
4. The run is listed: **Show in 3D** isolates the parts that differ, **Report** opens the report.

## The steps

**1. Run it without rules.**

    python -m worldstudio bom-check ASSEMBLY.step README.md --parts-dir hardware/ARM --out report.md --json report.json \
        --html exploded.html

It prints `N rows agree, M differ, K kinds of part not in the BOM`; the exit status is 0 (nothing differs), 1 (something does) or
2 (an input error). The report opens with **To look at**, then every row by section.

**2. Read the first report.** Each row gets one result:

| Result | Meaning | Usually |
|---|---|---|
| ✓ | the same number in the assembly | |
| ✓ (BOM includes spares) | a "14+" row with fewer in the assembly | fine: screws bought by the bag |
| ✓ (BOM: no count) | "Several" | check the type, not the count |
| **differs** | another number | a BOM typo, a part counted per pack, or a part the drawing leaves out |
| **more than listed** | more in the assembly than "N+" | the BOM is short: order more |
| **not in the assembly** | nothing in the assembly fits the row | a part the CAD simplified, a wrong length, or a section that is not the assembly |
| not in the assembly (optional) | listed in the rules as optional | |
| not drawn | electronics, cables, tools (the rules' `not_modelled` words) | |
| **not in the BOM** (a part, no row) | an assembly part no row accounts for | a part to add to the BOM, or one the rules should name |

Notes beside a row: *found as F6803ZZ: check the variant* (the code was found inside a longer one: a flanged bearing for a plain
one, an `-XIAO` low head), *closest: …* (candidates the tool would not take on its own: the same screw family at another length,
pins of other sizes), **no own file** (a made row whose STEP file is not in `--parts-dir`).

**3. Look at the doubtful ones in the exploded assembly.** Matching names to a BOM is never perfect, so every doubtful row is
looked at by a person. `--html exploded.html` writes the assembly as one page (opens offline, about 3–4 MB for 300 parts):

- the assembly in 3D, each part coloured by its result: grey agrees, **orange** differs from the BOM, **red** is in no BOM row,
  **amber** is a variant to check; the chips in the header hide or show each kind;
- two explode sliders: the sub-assemblies apart from the whole, the parts apart within their sub-assembly;
- a click on a part (or its line in the list) shows its name, how many, its sub-assembly and path, its size and volume, and the
  BOM row it matched: section, row, file or specification, quantity, result, the note, the closest candidates, its own file;
- *Others: ghosted / hidden* isolates the selection, *hide small parts* takes the screws and pins away, *Colour: sub-assembly*
  shows the structure; the list groups by result (with the BOM rows that have no part at the end) or by sub-assembly, and searches.

Check sizes there against the specifications (a screw's length, a bearing's bore) and open a part's own STEP file where it matters.

**4. Write the decisions into the rules file and run again.** Only decisions, never results:

```yaml
skip_sections: [consumables bom, about fixing, camera mount]   # tables that are not this assembly (a power box, tools)
optional: [XT30_blank_plug]                                    # made parts the README marks optional
not_modelled: [cable, board, screwdriver, clamp]               # bought items never drawn
match:                                                         # a row the scoring cannot place -> assembly part names
  AXK5578: [6-THRUST-BEARING-OD78ID55H5]
notes:                                                         # said in the report beside the row or the part
  2-CD: "the assembly has a disc at 8 joint ends"
```

The report that remains is the list of real differences, with your notes: hand it to whoever owns the BOM, or fix the BOM and run
again until it is clean (exit 0). Keep the rules file next to the BOM, under version control, so the next revision is checked the
same way.

**5. Follow-up checks the BOM check points to.** It compares names and counts, not function. Where a part's geometry matters,
check it: a gear pair's pitch and backlash over the travel (`tools/rack_pinion_check.py`: the level 1 check in the reBot case
study), a bearing's seat, a screw's thread length against the parts it clamps.

## Joints, motion and collisions (the exploded page)

The page's **Joints & motion** section turns the assembly into a simple mechanism (`worldstudio/bom_motion.py`):

- **+ Joint**: its name; *turns* (degrees) or *slides* (mm); what it sits *on* (the base, or another joint: it moves with it); what it
  *moves* (whole sub-assemblies ticked, and parts clicked in the view: *+ clicked part*, *+ all of its kind*); its **axis**: *from
  clicked part* lists that part's cylinders found on its mesh (holes, shafts, bearing seats: diameter, how far round, direction) and
  takes one, or along X / Y / Z through the clicked part, or typed; its limits; *Follows* another joint at a ratio (a rack after its
  pinion: mm per degree).
- A slider per joint moves its body and everything on it; the axis being edited or moved is drawn as a blue line.
- **Check collisions** (in the studio): every pair of parts in different bodies, on the scan's full meshes (Coal); pairs already
  touching as built (a screw in its hole, a bearing in its seat) are left out. Colliding parts turn red and are listed (a click selects
  one), pairs closer than *near* are listed too. *while moving* checks at each move (about 0.05 s for 300 parts).
- **⇆** sweeps a joint over its whole travel (the others where they are): where it first touches something each way, with the two
  parts. *Use as limits* sets the joint's limits just inside those stops.
- The joints are kept with the run (`design/bom/RUN/joints.json`); *Export* / *Import* move them as JSON (a standalone page moves its
  parts but cannot check collisions).

**Setting the joints by hand** (the CAD cannot give everything: a wrist's bodies, the real limits):

- *Explode: along joints* pulls each joint's body out along its axis, away from its parent, down the chain; the body of the joint being
  edited goes along the axis being tried. Each joint's interface opens (a shaft out of its bearing, a flange off its motor): the
  right axis slides it out cleanly, a wrong one tilts it.
- **Find axis** (in the joint editor, once *On* and *Moves* are set): the full cylinders of the parts on both sides (motors, bearings,
  shafts, holes), each tried by turning the body ±5° and ±10° with everything on it, the free ones swept for their range; listed best
  first (✓ turns, ✗ blocked) and drawn in the view (green, grey); choosing one sets the axis, *use its range as limits* the limits.
  The CAD's own range can stop short (a bearing or a motor drawn as one solid, a screw filed in the other side's sub-assembly): check
  the limits against the drawing or the data sheet and type them.
- *Drive*: the joint's effort (N m or N) and speed (rad/s or m/s) limits, for the URDF.

**Simulation model** (under the joints): *Build URDF* makes a link a joint and the base (`worldstudio/bom_urdf.py`). The parts' masses:
typed in the list (kg each), else a motor's datasheet mass from robotnode's actuator library (matched by its code: `DM-J4310`), else
the part's volume times the density of its BOM section (printed, metal, bought: editable, g/cm³). Collision shapes: a hull a part,
convex pieces a link, or one hull a link. Followers become URDF `<mimic>`. *download model (.zip)* gives the URDF and its meshes
(the run's `model/`); it loads in MuJoCo, Steel and Isaac (robotnode runners).

A CAD tree does not always follow the joints: a bracket drawn at the assembly's top level, screws kept in a base sub-assembly. A
small part (or one drawn at the top level) that touches parts of one moving body only goes with that body; anything else is assigned
by clicking it into the joint.

## How it matches

- **Made parts** (rows naming a STEP file): the file name against the assembly's part names, with `-`, `_`, spaces and case
  ignored (`01-Rail-Bracket.step` is `01_Rail_Bracket`). A near name (difflib, 0.85) is offered as *closest*, never taken.
  Made rows go first and take their parts.
- **Bought parts** (rows with a specification): every remaining assembly part is scored: the specification's codes as words (4:
  `HM3-12` in `7-HM3-12`), inside a longer code (3, a variant note), by their number (3: `DM4310` in `DM-J4310`), the same family
  at another size (1.5: `HM3-25` against `HM3-26`); the dimensions in order (2.5: `30x9x2` in `L30W9H2`); a size of 10 or more in
  the name (1 each: `170` in `RAIL-170`); the description's words (1.5 each), and 1.5 more when the part is named by those words
  alone (`SLIDER`). A part is taken at 3 or more when it is the single best; 1.5 to 3 is offered as *closest*.
- **Counts**: a plain number must match; "N+" passes with fewer (spares) and is flagged with more; "Several" is not counted.

## Limits

- It trusts the STEP's part names. A STEP exported with generic names (`Part1`, `Body`) cannot be matched by name: name the parts
  in the CAD, or use `match:` for each.
- It counts solids. A part drawn as several bodies counts several times; a sub-assembly bought as one item (a motor with its
  screws) counts as its pieces unless the STEP keeps it as one part.
- Bought items the CAD does not draw (electronics, cables, glue, tools) can only be listed as not drawn.
- It does not check that a specification is right for its use (a screw long enough, a bearing's load), only that the parts agree.
