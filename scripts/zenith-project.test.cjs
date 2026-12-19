const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const os=require('node:os');
const path=require('node:path');
const {inside,validateTeam,planTeamDeploy,applyTeamDeploy,MANIFEST}=require('./zenith-project.cjs');
const repo=path.resolve(__dirname,'..');
const generated='TeamCode/src/main/java/org/firstinspires/ftc/teamcode/zenith/generated/';
const assets='TeamCode/src/main/assets/autos/';
function fixture(t) {
  const root=fs.mkdtempSync(path.join(os.tmpdir(),'biobuzz-zenith-'));
  t.after(()=>{
    const full=path.resolve(root), parent=path.resolve(os.tmpdir())+path.sep;
    assert.ok(full.startsWith(parent+'biobuzz-zenith-'),'verify exact temporary deletion boundary');
    fs.rmSync(full,{recursive:true,force:true});
  });
  for (const file of ['autos','zenith.json','package.json','package-lock.json','TeamCode/build.gradle','TeamCode/src/main/java']) {
    const target=path.join(root,file); fs.mkdirSync(path.dirname(target),{recursive:true});
    fs.cpSync(path.join(repo,file),target,{recursive:true});
  }
  // The archived pollen routine is restored in the fixture so its reserved-wrapper rules stay covered.
  const pollen='autos/pollen-navigation-test.auto.json', archived='autos/old/pollen-navigation-test.auto.json';
  if (!fs.existsSync(path.join(root,pollen))) {
    fs.copyFileSync(path.join(root,archived),path.join(root,pollen));
    const wrapper=path.join(root,'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenAuto.java');
    fs.writeFileSync(wrapper,fs.readFileSync(wrapper,'utf8').replace(/^@Disabled\r?\n/m,''));
  }
  // Fixture imports public CLI code from the pinned repository dependency, not a mutable copied package.
  return root;
}
function write(root,file,value) {
  const full=inside(root,file); fs.mkdirSync(path.dirname(full),{recursive:true});
  fs.writeFileSync(full,typeof value === 'string' ? value : JSON.stringify(value,null,2)+'\n');
}
function read(root,file) { return JSON.parse(fs.readFileSync(inside(root,file),'utf8')); }
function routine(root,name='fixture-route') {
  const auto={formatVersion:4,name,title:'Fixture '+name,alliance:'RED',field:'autos/field/pollen-test.field.json',
    robot:'autos/robot.json',start:{pose:{xIn:0,yIn:0,headingRad:0}},
    steps:[{id:'stop',kind:'command',name:'stopAll'}]};
  write(root,'autos/'+name+'.auto.json',auto); return auto;
}
test('canonical project validates; deploy/redeploy is deterministic and pollen has one Test wrapper',async t=>{
  const root=fixture(t); validateTeam(root);
  const first=await planTeamDeploy(root);
  assert.ok(first.writes.length); applyTeamDeploy(first);
  const second=await planTeamDeploy(root);
  assert.equal(second.writes.length,0); assert.deepEqual(second.removals,[]);
  assert.ok(fs.existsSync(inside(root,assets+'pollen-navigation-test.auto.json')));
  assert.ok(fs.existsSync(inside(root,assets+'pollen-test.field.json')));
  assert.ok(!fs.existsSync(inside(root,generated+'PollenNavigationTestAuto.java')));
  const manifest=read(root,MANIFEST);
  assert.equal(manifest.cliVersion,'0.1.2');
  assert.equal(Object.keys(manifest.outputs).filter(f=>f.endsWith('.auto.json')).length,validateTeam(root).files.length);
});
test('add, rename, delete remove only obsolete managed assets and wrappers',async t=>{
  const root=fixture(t); routine(root); applyTeamDeploy(await planTeamDeploy(root));
  assert.ok(fs.existsSync(inside(root,generated+'FixtureRouteAuto.java')));
  const old='autos/fixture-route.auto.json';
  const auto=read(root,old); auto.name='renamed-route'; auto.title='Renamed route';
  fs.unlinkSync(inside(root,old)); write(root,'autos/renamed-route.auto.json',auto);
  const rename=await planTeamDeploy(root);
  assert.ok(rename.removals.includes(generated+'FixtureRouteAuto.java'));
  assert.ok(rename.removals.includes(assets+'fixture-route.auto.json'));
  applyTeamDeploy(rename);
  assert.ok(fs.existsSync(inside(root,generated+'RenamedRouteAuto.java')));
  fs.unlinkSync(inside(root,'autos/renamed-route.auto.json'));
  applyTeamDeploy(await planTeamDeploy(root));
  assert.ok(!fs.existsSync(inside(root,generated+'RenamedRouteAuto.java')));
  assert.equal((await planTeamDeploy(root)).writes.length,0);
});
test('unmanaged Java or stale selectable assets are rejected without touching them',async t=>{
  for (const file of [generated+'HandWrittenAuto.java',assets+'orphan.auto.json']) {
    const root=fixture(t); write(root,file,'preserve me');
    await assert.rejects(planTeamDeploy(root),/Unmanaged\/stale selectable output/);
    assert.equal(fs.readFileSync(inside(root,file),'utf8'),'preserve me');
  }
});
test('raw CLI duplicate pollen stub is detected and safely removed by team deployment',async t=>{
  const root=fixture(t);
  const preview=(await planTeamDeploy(root)).preview;
  write(root,generated+'PollenNavigationTestAuto.java',preview.actions.find(a=>a.path === generated+'PollenNavigationTestAuto.java').content);
  const plan=await planTeamDeploy(root);
  assert.deepEqual(plan.removals,[generated+'PollenNavigationTestAuto.java']);
  applyTeamDeploy(plan); assert.equal((await planTeamDeploy(root)).writes.length,0);
});
test('edited reserved duplicate is preserved, and handwritten duplicate wrappers are refused',async t=>{
  const root=fixture(t);
  write(root,generated+'PollenNavigationTestAuto.java','/** GENERATED by zenith deploy from autos/pollen-navigation-test.auto.json. */ user edit');
  await assert.rejects(planTeamDeploy(root),/Unmanaged reserved wrapper collision/);
  fs.unlinkSync(inside(root,generated+'PollenNavigationTestAuto.java'));
  write(root,'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Duplicate.java',
    '@Autonomous(name="Duplicate") class Duplicate { String autoName() { return "pollen-navigation-test"; } }');
  assert.throws(()=>validateTeam(root),/Duplicate selectable handwritten wrapper/);
});
test('one other-alliance mirror wrapper per routine is allowed; same-alliance or second mirrors are refused',t=>{
  const root=fixture(t);
  routine(root,'mirror-route');
  const wrapper=(cls,alliance)=>'@Autonomous(name="'+cls+'") class '+cls+' { String autoName() { return "mirror-route"; } '
    +'Object createRobot() { return new BioBuzzRobot(TurretSubsystem.Alliance.'+alliance+'); } }';
  const dir='TeamCode/src/main/java/org/firstinspires/ftc/teamcode/';
  write(root,dir+'MirrorBlue.java',wrapper('MirrorBlue','BLUE'));
  validateTeam(root);
  write(root,dir+'MirrorBlueAgain.java',wrapper('MirrorBlueAgain','BLUE'));
  assert.throws(()=>validateTeam(root),/Duplicate mirrored wrapper for mirror-route/);
  fs.unlinkSync(inside(root,dir+'MirrorBlueAgain.java'));
  write(root,dir+'SameRed.java',wrapper('SameRed','RED'));
  assert.throws(()=>validateTeam(root),/Duplicate selectable handwritten wrapper for mirror-route/);
});
test('routine waivers suppress listed findings with a reason and stale waivers are refused',async t=>{
  const root=fixture(t);
  const auto=routine(root,'waiver-route');
  auto.steps=Array.from({length:8},(_,i)=>({id:'wait'+(i+1),kind:'wait',seconds:5}));
  write(root,'autos/waiver-route.auto.json',auto);
  // 40 s nominal gives a TIME_BUDGET error: the optimistic end is 32 s, over the 30 s period.
  await assert.rejects(planTeamDeploy(root),/validation errors/);
  const metadata=read(root,'autos/routines.json');
  metadata.waivers['waiver-route']={TIME_BUDGET:'Test keeps this long routine.'};
  write(root,'autos/routines.json',metadata);
  const plan=await planTeamDeploy(root);
  assert.ok(plan.writes.some(([file])=>file===assets+'waiver-route.auto.json'));
  assert.ok(plan.writes.some(([file])=>file===generated+'WaiverRouteAuto.java'));
  assert.equal(plan.preview.errors,0);
  assert.ok(plan.preview.actions.some(action=>action.kind==='copy' && action.path===assets+'waiver-route.auto.json'));
  applyTeamDeploy(plan);
  assert.equal((await planTeamDeploy(root)).writes.length,0);
  metadata.waivers['missing-route']={TIME_BUDGET:'Stale waiver.'};
  write(root,'autos/routines.json',metadata);
  assert.throws(()=>validateTeam(root),/not in autos/);
});
test('unknown profiles, unbounded waits and ignored group timeouts fail before deployment',t=>{
  let root=fixture(t), metadata=read(root,'autos/routines.json');
  metadata.reserved['pollen-navigation-test'].profile='UNKNOWN'; write(root,'autos/routines.json',metadata);
  assert.throws(()=>validateTeam(root),/unknown hardware profile/);
  root=fixture(t); const auto=routine(root);
  auto.steps=[{kind:'wait',until:'queueFull'}]; write(root,'autos/fixture-route.auto.json',auto);
  assert.throws(()=>validateTeam(root),/condition waits require timeoutS/);
  for (const kind of ['sequence','parallel','branch']) {
    root=fixture(t); const grouped=routine(root);
    grouped.steps=[{id:'ignoredTimeout',kind,timeoutS:1,steps:[]}];
    write(root,'autos/fixture-route.auto.json',grouped);
    assert.throws(()=>validateTeam(root),/group timeoutS is ignored/);
  }
});
test('edited obsolete managed outputs are preserved for reconciliation',async t=>{
  const root=fixture(t); routine(root); applyTeamDeploy(await planTeamDeploy(root));
  fs.unlinkSync(inside(root,'autos/fixture-route.auto.json'));
  write(root,generated+'FixtureRouteAuto.java','user change');
  await assert.rejects(planTeamDeploy(root),/Obsolete managed file was edited/);
  assert.equal(fs.readFileSync(inside(root,generated+'FixtureRouteAuto.java'),'utf8'),'user change');
});
test('manifest traversal and arbitrary source deletion paths are refused',async t=>{
  const root=fixture(t);
  write(root,MANIFEST,{outputs:{'../outside.java':'unused'}});
  await assert.rejects(planTeamDeploy(root),/outside managed outputs/);
  assert.throws(()=>inside(root,'../outside'),/escapes project/);
  assert.throws(()=>inside(root,path.resolve(root,'..','outside')),/project-relative/);
});
test('profile mismatch is rejected with routine, step and capability',t=>{
  const root=fixture(t), file='autos/pollen-navigation-test.auto.json';
  const auto=read(root,file); auto.steps.unshift({id:'badDepollinator',kind:'command',name:'depollinatorDeploy'});
  write(root,file,auto);
  assert.throws(()=>validateTeam(root),/pollen-navigation-test.*depollinatorDeploy requires depollinator outside POLLEN_TEST/);
});
test('unknown arguments, commands and presets fail before deployment',t=>{
  for (const step of [
    {kind:'command',name:'notRegistered'},
    {kind:'command',name:'intakeOn',args:{bogus:1}},
    {kind:'command',name:'shootPreset',args:{preset:'missing',seconds:1}},
    {kind:'command',name:'intakeSet',args:{power:2}},
    {kind:'command',name:'aim',args:{spin:'true'}},
    {kind:'command',name:'flywheelSpinUp',args:{rpm:0}}
  ]) {
    const root=fixture(t), auto=routine(root); auto.steps=[step]; write(root,'autos/fixture-route.auto.json',auto);
    assert.throws(()=>validateTeam(root),/unknown|bounds|invalid|is required/);
  }
});
test('malformed JSON, unsupported versions, filename mismatches and duplicate IDs are refused',async t=>{
  let root=fixture(t); write(root,'autos/broken.auto.json','{'); assert.throws(()=>validateTeam(root),SyntaxError);
  root=fixture(t); let auto=routine(root); auto.formatVersion=999; write(root,'autos/fixture-route.auto.json',auto);
  await assert.rejects(planTeamDeploy(root),/validation errors/);
  root=fixture(t); auto=routine(root); auto.name='different'; write(root,'autos/fixture-route.auto.json',auto);
  assert.throws(()=>validateTeam(root),/file stem/);
  root=fixture(t); auto=routine(root); auto.steps.push({...auto.steps[0]}); write(root,'autos/fixture-route.auto.json',auto);
  assert.throws(()=>validateTeam(root),/Duplicate.*step IDs/);
});
test('catalog/Java resource mismatch and runtime/CLI pin changes are refused',t=>{
  let root=fixture(t), robot=read(root,'autos/robot.json'); robot.commands[0].requires=['gate']; write(root,'autos/robot.json',robot);
  assert.throws(()=>validateTeam(root),/requirements disagree/);
  root=fixture(t); robot=read(root,'autos/robot.json'); robot.kinematics.follower.version='other'; write(root,'autos/robot.json',robot);
  assert.throws(()=>validateTeam(root),/Pinned/);
});
// ---- Planner piece model (doc/ZenithParityAudit.md, 2026-11-23): the editor's ledger must model every Java command
// that feeds the shooter, must not turn an intake step's collect count into a launch, and must read queue conditions.
const {ledgerReport}=require('./zenith-ledger.cjs');
function editRobot(root,edit) { const robot=read(root,'autos/robot.json'); edit(robot); write(root,'autos/robot.json',robot); }
const commandIn=(robot,name)=>robot.commands.find(c=>c.name === name);
test('a command that feeds the shooter with no launch model is refused',t=>{
  for (const name of ['volley','shoot','feedManual','shootPreset','gateOpen']) {
    const root=fixture(t); editRobot(root,robot=>{ delete commandIn(robot,name).ledger; });
    assert.throws(()=>validateTeam(root),new RegExp(name+' feeds the shooter in Java'));
  }
  let root=fixture(t); editRobot(root,robot=>{ commandIn(robot,'volley').ledger={launches:5}; });
  assert.throws(()=>validateTeam(root),/volley feeds the shooter/); // above capacity.max
  root=fixture(t); editRobot(root,robot=>{ commandIn(robot,'feedManual').ledger={launches:0}; });
  assert.throws(()=>validateTeam(root),/feedManual runs the transfer into the flywheel, but robot.json says it launches nothing/);
  root=fixture(t); editRobot(root,robot=>{ commandIn(robot,'volley').ledger={launches:4,launch:4}; });
  assert.throws(()=>validateTeam(root),/volley: ledger.launch is not read/);
  root=fixture(t); editRobot(root,robot=>{ delete robot.capacity; });
  assert.throws(()=>validateTeam(root),/no capacity.max/);
});
test('an intake command with a launch hint and a queue condition without a reading are refused',t=>{
  let root=fixture(t); editRobot(root,robot=>{ commandIn(robot,'loadUntilFull').ledger={launches:0}; });
  assert.throws(()=>validateTeam(root),/loadUntilFull runs the intake: it must have no ledger.launches/);
  root=fixture(t); editRobot(root,robot=>{ delete robot.conditions.find(c=>c.name === 'queueFull').ledger; });
  assert.throws(()=>validateTeam(root),/condition queueFull reads the queue sensor/);
});
test('a measured shot preset makes shootPreset launch',t=>{
  const root=fixture(t), file='TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutonomousShotPresets.java';
  const source=fs.readFileSync(inside(root,file),'utf8');
  const measured=source.replace(/(new Preset\("diagnostic-example",[^,]+,[^,]+,[^,]+,\s*)false/,'$1true');
  assert.notEqual(measured,source); write(root,file,measured);
  assert.throws(()=>validateTeam(root),/shootPreset: AutonomousShotPresets now has a measured preset/);
});
test('headless ledger: a volley launches the preload and tips the hive; team warnings explain the rest',async t=>{
  const root=fixture(t);
  write(root,'autos/ledger-check.auto.json',{formatVersion:4,name:'ledger-check',title:'Ledger check',alliance:'RED',
    start:{pose:{xIn:-12,yIn:-64.2,headingRad:1.5708},holds:{pollen:3}},steps:[
      {id:'out',kind:'path',segments:[{kind:'line',from:'current',to:{xIn:-12,yIn:-40.2,provenance:'TEST'}}],
        heading:{mode:'constant',headingRad:1.5708}},
      {id:'shot',kind:'command',name:'volley'},
      {id:'check',kind:'branch',condition:'commandFailed',then:[{id:'late',kind:'command',name:'stopAll'}],else:[]},
      {id:'sideOn',kind:'path',segments:[{kind:'line',from:'current',to:{xIn:-30,yIn:-40.2,provenance:'TEST'}}],
        heading:{mode:'constant',headingRad:0}},
      {id:'collect',kind:'command',name:'intakeOn'},
      {id:'counted',kind:'command',name:'volley',expect:{launchesInto:'hiveRedUpCell',count:0}}]});
  const [report]=await ledgerReport(root,['autos/ledger-check.auto.json']);
  const shot=report.rows.find(r=>r.step === 'shot');
  assert.equal(shot.heldBefore,3); assert.equal(shot.launched,4); assert.equal(shot.heldAfter,0);
  assert.match(shot.detail,/hiveRed tipped/);
  assert.ok(shot.notes.some(n=>/ASSUMED/.test(n)) && shot.notes.some(n=>/"count": 3/.test(n)));
  assert.equal(report.rows.find(r=>r.step === 'counted').launched,0); // expect.count overrides the hint
  const codes=report.warnings.map(w=>w.step+' '+w.code);
  assert.ok(codes.includes('check BRANCH_ASSUMED')); assert.ok(codes.includes('collect COLLECT_UNDECLARED'));
});
test('headless ledger: a shot at the robot\'s left raises no turret warning',async t=>{
  const root=fixture(t);
  // Heading 0 (nose +X) directly below the red up cell's middle (-12.75, -9.29): the cell is straight left (+90 deg).
  // The 388.8279-degree turret travel reaches every bearing, so the old dead-zone warning no longer applies.
  write(root,'autos/full-arc.auto.json',{formatVersion:4,name:'full-arc',title:'Full arc',alliance:'RED',
    start:{pose:{xIn:-14.75,yIn:-64.2,headingRad:0},holds:{pollen:4}},steps:[
      {id:'out',kind:'path',segments:[{kind:'line',from:'current',to:{xIn:-14.75,yIn:-40.2,provenance:'TEST'}}],
        heading:{mode:'constant',headingRad:0}},
      {id:'shot',kind:'command',name:'volley'}]});
  const [report]=await ledgerReport(root,['autos/full-arc.auto.json']);
  assert.equal(report.rows.find(r=>r.step === 'shot').launched,4);
  assert.deepEqual(report.warnings,[],JSON.stringify(report.warnings));
});
// The path planner's robot overlay and the Zenith robot file must show the same dimensions, pod positions,
// turret pivot and Limelight mount. The official Zenith editor does not display these custom fields; this keeps
// the in-repo pather/auto creator and autos/robot.json from drifting apart.
test('path-planner geometry overlay matches autos/robot.json',t=>{
  const vm=require('node:vm');
  const html=fs.readFileSync(inside(repo,'tools/path-planner/biobuzz-path-planner-v4.html'),'utf8');
  const start=html.indexOf('const ROBOT_GEOMETRY = Object.freeze(');
  assert.ok(start >= 0,'planner has no ROBOT_GEOMETRY block');
  const end=html.indexOf('\n});',start);
  assert.ok(end > start,'planner ROBOT_GEOMETRY block is not closed');
  const sandbox=vm.createContext({Object});
  vm.runInContext(html.slice(start,end+4)+'\nthis.geometry = ROBOT_GEOMETRY;',sandbox);
  const planner=sandbox.geometry, robot=read(repo,'autos/robot.json'), cfg=robot.shooter.robotGeometry;
  const same=(a,b,label)=>assert.ok(Math.abs(a-b) < 1e-9,label+': '+a+' != '+b);
  same(planner.footprint.frontIn,cfg.footprintIn.frontIn,'front extent');
  same(planner.footprint.rearIn,cfg.footprintIn.rearIn,'rear extent');
  same(planner.footprint.leftIn,cfg.footprintIn.leftIn,'left extent');
  same(planner.footprint.rightIn,cfg.footprintIn.rightIn,'right extent');
  same(planner.footprint.leftIn,planner.footprint.rightIn,'symmetric left/right extents');
  same(planner.footprint.deployedFrontIn,cfg.footprintIn.deployedFrontIn,'deployed front extent');
  same(planner.footprint.lengthIn,cfg.footprintIn.lengthIn,'chassis length');
  same(planner.footprint.widthIn,cfg.footprintIn.widthIn,'chassis width');
  // The official Zenith box is one static rectangle; derive it from the extents.
  same(cfg.footprintIn.frontIn+cfg.footprintIn.rearIn,robot.footprint.startIn.lengthIn,'official length');
  same(cfg.footprintIn.leftIn+cfg.footprintIn.rightIn,robot.footprint.startIn.widthIn,'official width');
  same(-(cfg.footprintIn.frontIn-cfg.footprintIn.rearIn)/2,robot.footprint.centreOfRotationIn.xIn,'official CoR X');
  same((cfg.footprintIn.rightIn-cfg.footprintIn.leftIn)/2,robot.footprint.centreOfRotationIn.yIn,'official CoR Y');
  same(planner.footprint.centreOfRotationIn.xIn,robot.footprint.centreOfRotationIn.xIn,'planner CoR X');
  same(planner.footprint.centreOfRotationIn.yIn,robot.footprint.centreOfRotationIn.yIn,'planner CoR Y');
  assert.ok((html.match(/g\.footprint\.centreOfRotationIn\.xIn/g)||[]).length >= 2,'planner prints the box centre of rotation');
  same(robot.footprint.startIn.lengthIn,robot.footprint.expandedIn.lengthIn,'expanded length');
  same(robot.footprint.startIn.widthIn,robot.footprint.expandedIn.widthIn,'expanded width');
  assert.ok(cfg.footprintIn.deployedFrontIn > cfg.footprintIn.frontIn,'deployed front must exceed the up front');
  same(planner.trackedPoint.xIn,cfg.odometry.trackedPointIn.xIn,'tracked point X');
  same(planner.trackedPoint.yIn,cfg.odometry.trackedPointIn.yIn,'tracked point Y');
  same(planner.xPod.forwardIn,cfg.odometry.xPod.forwardIn,'X pod forward');
  same(planner.xPod.leftIn,cfg.odometry.xPod.leftIn,'X pod left');
  same(planner.yPod.forwardIn,cfg.odometry.yPod.forwardIn,'Y pod forward');
  same(planner.yPod.leftIn,cfg.odometry.yPod.leftIn,'Y pod left');
  same(planner.pinpointOffsetsMm.x,cfg.odometry.pinpointSetOffsetsMm.xOffsetMm,'Pinpoint x offset');
  same(planner.pinpointOffsetsMm.y,cfg.odometry.pinpointSetOffsetsMm.yOffsetMm,'Pinpoint y offset');
  same(planner.turret.pivotForwardIn,cfg.turret.pivotIn.forwardIn,'turret pivot forward');
  same(planner.turret.pivotLeftIn,cfg.turret.pivotIn.leftIn,'turret pivot left');
  same(planner.limelight.fromPivotForwardMm,cfg.limelight.fromPivotMm.forwardMm,'camera from pivot forward');
  same(planner.limelight.fromPivotLeftMm,cfg.limelight.fromPivotMm.leftMm,'camera from pivot left');
  same(planner.limelight.heightMm,cfg.limelight.heightMm,'camera height');
  same(planner.limelight.pitchUpDeg,cfg.limelight.pitchUpDeg,'camera pitch');
  // The planner draws the lens at turret home; check the same rotation the config records.
  const yaw=planner.turret.mountZeroYawDeg*Math.PI/180, px=planner.limelight.fromPivotForwardMm/25.4;
  const home={forwardIn:planner.turret.pivotForwardIn+px*Math.cos(yaw),
              leftIn:planner.turret.pivotLeftIn+px*Math.sin(yaw),
              heightIn:planner.limelight.heightMm/25.4};
  same(home.forwardIn,cfg.limelight.positionAtHomeIn.forwardIn,'camera home forward');
  same(home.leftIn,cfg.limelight.positionAtHomeIn.leftIn,'camera home left');
  same(home.heightIn,cfg.limelight.positionAtHomeIn.heightIn,'camera home height');
});
// Settings -> Robot counts a number as a placeholder or needing measurement only when its provenance starts
// with one of Zenith's labels. A note such as FROM JAVA alone is read as needing measurement, so every row the
// tab lists must lead with a label; only the genuinely unmeasured values may be unsettled.
test('Zenith Robot tab rows use Zenith provenance labels and leave only three values unsettled',async()=>{
  const {PROVENANCE_LABELS}=await import('@horizon36596/zenith-core');
  const robot=read(repo,'autos/robot.json');
  const rows=[
    ['start length',['footprint','startIn'],'lengthIn'],['start width',['footprint','startIn'],'widthIn'],
    ['expanded length',['footprint','expandedIn'],'lengthIn'],['expanded width',['footprint','expandedIn'],'widthIn'],
    ['turning centre x',['footprint','centreOfRotationIn'],'xIn'],['turning centre y',['footprint','centreOfRotationIn'],'yIn'],
    ['height',['heightIn'],'value'],['top forward',['kinematics','maxForwardVelInPerS'],'value'],
    ['top strafe',['kinematics','maxStrafeVelInPerS'],'value'],['acceleration',['kinematics','accelInPerS2'],'value'],
    ['braking forward',['kinematics','forwardDecelInPerS2'],'value'],['braking sideways',['kinematics','strafeDecelInPerS2'],'value'],
    ['turning speed',['kinematics','maxAngularVelRadPerS'],'value'],['default path speed',['kinematics','defaultPathSpeedFraction'],'value'],
    ['settle time',['kinematics','settleS'],'value'],['track width',['kinematics','drivetrain','trackWidthIn'],'value'],
    ['wheel base',['kinematics','drivetrain','wheelBaseIn'],'value'],['wheel response',['kinematics','drivetrain','wheelResponseRatePerS'],'value'],
    ['clearance',['footprint','clearanceIn'],'value'],['capacity',['capacity'],'max'],['shooter settle',['shooter','settleS'],'value'],
  ];
  const labels=[...PROVENANCE_LABELS].sort((a,b)=>b.length-a.length);
  const labelOf=text=>{const upper=(text??'').trim().toUpperCase();
    return labels.find(label=>upper===label||upper.startsWith(label+':')||upper.startsWith(label+' '))??null;};
  const unsettled=[];
  for(const [id,pathKeys,key] of rows){
    const holder=pathKeys.reduce((value,pathKey)=>value&&value[pathKey],robot);
    if(!holder||typeof holder[key]!=='number') continue;
    const label=labelOf(holder.provenance);
    assert.ok(label,id+': provenance must start with a Zenith label, got '+(holder.provenance??'none'));
    if(label==='PLACEHOLDER'||label==='NEEDS MEASUREMENT') unsettled.push(id);
  }
  assert.deepEqual(unsettled,['height','acceleration','turning speed']);
});
// The planner draws the measured footprint at path points. The front extent is adaptive: the depollinator only
// changes the front (251.702 mm up, 357.283 mm deployed), so a point is drawn long exactly where the step order
// has the arm out. Zenith's own editor keeps one static box, so this is the team-side picture of the real robot.
test('path-planner adapts the front extent to depollinator deployment',t=>{
  const vm=require('node:vm');
  const html=fs.readFileSync(path.join(repo,'tools/path-planner/biobuzz-path-planner-v4.html'),'utf8');
  const start=html.indexOf('function depollDeployedAfter(steps){');
  assert.ok(start>0,'planner has depollDeployedAfter');
  const end=html.indexOf('\n}',start);
  assert.ok(end>start,'depollDeployedAfter is not closed');
  const sandbox=vm.createContext({});
  vm.runInContext(html.slice(start,end+2)+'\nthis.states = depollDeployedAfter;',sandbox);
  const states=steps=>Array.from(sandbox.states(steps));   // a vm array has the other realm's prototype
  const depoll=mode=>({t:'act',act:'depoll',mode}), move=()=>({t:'move'});
  assert.deepEqual(states([]),[false],'nothing commanded, arm is up');
  assert.deepEqual(states([depoll('deploy')]),[false,true],'deploy step leaves it out');
  assert.deepEqual(states([depoll('deploy'),move(),depoll('home'),move()]),[false,true,true,false,false],
    'out from deploy until home');
  assert.deepEqual(states([depoll('home')]),[false,false],'home first stays up');
  assert.deepEqual(states([{t:'act',act:'intake',mode:'on'},move()]),[false,false,false],
    'other actions do not move the arm');
  assert.deepEqual(states([{...depoll('deploy'),par:true}]),[false,true],'a parallel deploy still commands the arm');
  // The ghost must use the same walker and the deployed front, and drawRobotBox must accept the override.
  const ghost=html.slice(html.indexOf('function drawPlacementGhost('),html.indexOf('// Heading the generated OpMode commands'));
  assert.match(ghost,/depollDeployedAt\(/,'ghost follows the step order');
  assert.match(ghost,/footprint\.deployedFrontIn/,'ghost uses the deployed front');
  assert.match(ghost,/drawRobotBox\(c, col, \.07, \.85, false, frontIn\)/,'ghost passes the front extent');
  assert.match(html,/function drawRobotBox\(c, col, fillA, strokeA, bold, frontIn\)/,'box accepts a front override');
  assert.match(html,/const front = \(frontIn \?\? ROBOT_FRONT\) \* k/,'override defaults to the up front');
});
