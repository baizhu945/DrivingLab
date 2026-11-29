-- Local physics-script host. The script namespace only sees simulation data.
local sources, configs = ...
local function vec(x, y, z) return {x=x or 0, y=y or 0, z=z or 0} end
local wheels, car, physics = {}, {index=0, ballast=0, isAIControlled=false}, {}
local sim = {}
car.wheels = {}
for i=0,3 do wheels[i], car.wheels[i] = {}, {} end
physics.wheels, physics.controllerInputs = wheels, {}
local time, message, events, motors, motor_called, disconnected = 0, nil, {}, {}, false, false
local function finite(x) return type(x) == 'number' and x == x and math.abs(x) < math.huge end
local ac = {Wheel={FrontLeft=0,FrontRight=1,RearLeft=2,RearRight=3}, INIConfig={}}
function ac.accessCarPhysics() return physics end
function ac.getCar(index) if index == 0 then return car end end
function ac.getSim() return sim end
function ac.getWindVelocity() return sim.windVelocity end
function ac.awakeCarPhysics() end -- the planar solver has no sleep state
function ac.log() end
function ac.setMessage(title, text, kind, duration)
  if not title or (title == '' and (not text or text == '')) then message=nil; return end
  message = {title=tostring(title), text=tostring(text or ''), kind=kind,
    expires=time + (finite(duration) and math.max(0, duration) or 2)}
end
function ac.addElectricTorque(wheel, value, replace)
  assert(wheels[wheel] and finite(value), 'invalid electric torque or wheel index')
  motors[wheel] = (replace and 0 or motors[wheel]) + value
  motor_called = true
end
function ac.overrideEngineTorque(value)
  if value == 0 then disconnected=true
  elseif value and value == value then error('unsupported engine torque curve override') end
end
function ac.setClutchMaxTorque(value)
  if value == 0 then disconnected=true
  elseif value ~= nil then error('unsupported clutch torque limit') end
end
local function zero_only(value)
  if value ~= 0 then error('unsupported mechanical drivetrain override') end
end
ac.setExtraTorque, ac.setDifferentialPower = zero_only, zero_only
ac.setDifferentialCoast, ac.setDifferentialPreload = zero_only, zero_only
local function scalar(value)
  return finite(value) or type(value)=='boolean' or (type(value)=='string' and #value<=4096)
end
function ac.broadcastSharedEvent(name, data)
  if type(name)~='string' then return end
  if type(data)=='table' then
    local packet, count = {}, 0
    for k,v in pairs(data) do
      local key = (type(k)=='string' and #k<=128) or math.type(k)=='integer'
      if key and scalar(v) then
        packet[k]=v; count=count+1
        if count>=256 then break end
      end
    end
    data=packet
  elseif data~=nil and not scalar(data) then
    return
  end
  -- A nil payload is still an event and should reach Lua subscribers.
  events[name]={payload=data}
end
function ac.INIConfig.carData(index, name)
  assert(index == 0, 'only the player car is available')
  local sections = configs[string.lower(name)] or {}
  return {get=function(_, section, key, default)
    local raw = (sections[string.upper(section)] or {})[string.upper(key)]
    if not raw then return default end
    if type(default)=='number' then return tonumber(raw) or default end
    if type(default)=='boolean' then return raw=='1' or string.lower(raw)=='true' end
    if type(default)=='table' then
      local xyz={}
      for v in string.gmatch(raw,'[^,]+') do xyz[#xyz+1]=tonumber(v) end
      return #xyz==3 and vec(xyz[1],xyz[2],xyz[3]) or default
    end
    return raw
  end}
end

local env={ac=ac, car=car, script={}, vec3=vec,
  assert=assert, error=error, type=type, tonumber=tonumber, tostring=tostring,
  select=select, ipairs=ipairs, pairs=pairs, next=next,
  rawget=rawget, rawset=rawset, unpack=table.unpack,
  os={clock=function() return time end, preciseClock=function() return time end}}
function env.setmetatable(value, methods)
  if methods then
    assert(not rawget(methods,'__gc') and not rawget(methods,'__close'),
           'car module finalizers are unsupported')
  end
  return setmetatable(value, methods)
end
for name, lib in pairs({math=math, string=string, table=table}) do
  env[name]={}
  for k,v in pairs(lib) do env[name][k]=v end
end
env.math.atan2 = math.atan
env.math.pow = function(a,b) return a^b end
-- Replays and session resets start from the same RNG state.
env.math.randomseed = function(a,b) return math.randomseed(a or 0, b or 0) end
env.math.randomseed()
env._G=env
local exhausted = false
env.pcall=function(fn,...)
  local result=table.pack(pcall(fn,...))
  if exhausted then error('car script instruction limit exceeded',0) end
  return table.unpack(result,1,result.n)
end
local modules, loading={}, {}
function env.require(name)
  if modules[name]~=nil then return modules[name] end
  assert(not loading[name], 'circular car module: '..name)
  local source=assert(sources[name], 'missing local car module: '..name)
  loading[name]=true
  local result=assert(load(source,'@'..name..'.lua','t',env))()
  loading[name]=nil
  if result==nil then result=true end
  modules[name]=result
  return result
end

local function update(frame, initializing)
  time=frame.time
  sim.dt, sim.time = frame.physics.dt, time
  for k,v in pairs(frame.weather) do sim[k]=v end
  for k,v in pairs(frame.car) do
    if k~='wheels' then car[k]=v end
  end
  for i=0,3 do
    for k,v in pairs(frame.car.wheels[i]) do car.wheels[i][k]=v end
  end
  for k,v in pairs(frame.physics) do physics[k]=v end
  for i=0,3 do
    for k,v in pairs(frame.wheels[i]) do wheels[i][k]=v end
    car.wheels[i].look, car.wheels[i].side = wheels[i].look, wheels[i].side
    car.wheels[i].contactPoint, car.wheels[i].contactNormal = wheels[i].contactPoint, wheels[i].contactNormal
  end
  motors, motor_called, disconnected, events = {[0]=0,0,0,0}, false, false, {}
  if initializing then
    env.require('script')
    assert(type(env.script.update)=='function','missing script.update(dt)')
  else
    env.script.update(physics.dt)
  end
  if message and message.expires <= time then message=nil end
  local channels = {}
  if type(physics.controllerInputs)=='table' then
    -- The public controller array has exactly 256 zero-based numeric slots.
    for i=0,255 do
      local value=rawget(physics.controllerInputs,i)
      if finite(value) then channels[i]=value end
    end
  end
  return {message=message, torques=motors, electric=motor_called, controllerInputs=channels,
          disconnected=disconnected, events=events}
end
return function(frame,initializing)
  exhausted=false
  local remaining=2000000
  debug.sethook(function()
    remaining=remaining-10000
    if remaining<=0 then exhausted=true; error('car script instruction limit exceeded',0) end
  end,'',10000)
  local ok,result = pcall(update, frame, initializing)
  debug.sethook()
  if not ok then error(result,0) end
  return result
end
