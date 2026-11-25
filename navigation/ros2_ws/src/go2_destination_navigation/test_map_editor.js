'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
global.Go2Planner=require('./planner_core.js');const E=require('./manual_editor_core.js'),P=global.Go2Planner;
const config=JSON.parse(fs.readFileSync(path.join(__dirname,'config/destinations.json'),'utf8'));
const tokens=fs.readFileSync(path.join(__dirname,'maps/map.pgm'),'utf8').replace(/#[^\n]*/g,'').trim().split(/\s+/);
const map={width:+tokens[1],height:+tokens[2],pixels:tokens.slice(4).map(Number)},model=new E.Model(map,config),initial=E.defaults(config);
let passed=0;function test(name,run){run();passed++;console.log('PASS '+name);}
function check(result){for(const p of Object.values(result.destinations)){const cell=P.worldToGrid(map,model.poseConfig,p);assert.equal(model.safe[cell.y*map.width+cell.x],1);if(p.kind==='named_place')continue;const q=E.inverse([p.x,p.y],result.grid),[l,b,r,t]=p.grid_bounds_local;assert.ok(q[0]>=l-1e-6&&q[0]<r+1e-6&&q[1]>=b-1e-6&&q[1]<t+1e-6);for(let i=0;i<4;i++)assert.ok(Math.abs(Math.hypot(p.grid_polygon_world[i][0]-p.grid_polygon_world[(i+1)%4][0],p.grid_polygon_world[i][1]-p.grid_polygon_world[(i+1)%4][1])-result.grid.cell_size_m)<1e-8);}}
test('initial configuration preserves all existing destination coordinates',()=>assert.deepEqual(model.generate(initial).destinations,config.destinations));
test('map display rotation never changes physical coordinates',()=>{const result=model.generate({...initial,view:-25});assert.deepEqual(result.destinations,config.destinations);assert.deepEqual(result.grid,config.grid);assert.equal(result.display.clockwise_degrees,-25);});
test('grid rotation keeps all generated destinations safe and in their squares',()=>{for(const angle of [-75,0,15.5,90]){const result=model.generate({...initial,angle});check(result);assert.ok(Math.abs(result.grid.yaw_rad-angle*Math.PI/180)<1e-10);assert.equal(result.map_coordinates_verified,false);}});
test('grid translation and size adjustments preserve geometry',()=>{for(const size of [.5,.75,2])check(model.generate({...initial,offsetX:.25,offsetY:-.4,size}));});
test('named places retain their original physical position when the grid changes',()=>{const named=JSON.parse(JSON.stringify(config)),id=Object.keys(named.destinations)[0];named.destinations[id].aliases=['入口'];const instance=new E.Model(map,named),result=instance.generate({...E.defaults(named),angle:30});const place=Object.values(result.destinations).find(p=>p.aliases.includes('入口'));assert.equal(place.x,named.destinations[id].x);assert.equal(place.y,named.destinations[id].y);assert.equal(place.kind,'named_place');});
test('invalid settings rejected',()=>{assert.throws(()=>model.generate({...initial,size:0}));assert.throws(()=>model.generate({...initial,angle:NaN}));});
test('another map rejected on import',()=>{const bad=JSON.parse(JSON.stringify(config));bad.map.sha256='other';assert.throws(()=>model.acceptsConfig(bad));});
test('unsafe imported destination rejected',()=>{const bad=JSON.parse(JSON.stringify(config));bad.destinations.TEST={x:999,y:999,yaw:0};assert.throws(()=>model.acceptsConfig(bad));});
test('export and reimport produce identical initial geometry',()=>{const output=model.generate({...initial,angle:23.4,offsetX:.1,size:.75,view:17});model.acceptsConfig(output);const loaded=new E.Model(map,output);assert.deepEqual(loaded.generate(E.defaults(output)).destinations,output.destinations);});
console.log(passed+' editor tests passed');
