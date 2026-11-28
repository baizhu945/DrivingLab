-- Script callbacks share session storage and read the player's planar pose.
local car_id, track_id, geometry, raycast = ...
local function vec(x,y,z) return {x=x or 0,y=y or 0,z=z or 0} end
local car = {index=0, wheels={}, position=vec(), look=vec(0,0,1), side=vec(1,0,0),
             up=vec(0,1,0), transform={position=vec()}, isLapValid=true, isLastLapValid=true, lapCount=0,
             previousLapTimeMs=0, timestamp=0, speedKmh=0,
             aabbSize=geometry.size, aabbCenter=geometry.center}
local function to_world(p)
  local o,s,u,f=car.transform.position,car.side,car.up,car.look
  return vec(o.x+p.x*s.x+p.y*u.x+p.z*f.x, o.y+p.x*s.y+p.y*u.y+p.z*f.y,
             o.z+p.x*s.z+p.y*u.z+p.z*f.z)
end
function car.transform:transformPoint(p) return to_world(p) end
local sim = {isReplayActive=false,isPaused=false,isInMainMenu=false}
local shared, stored, changes, scripts = {}, {}, {}, {}
local epoch=os.time()
math.randomseed(0,0)
local function lap_string(ms)
  return string.format('%d:%02d.%03d',math.floor(ms/60000),math.floor(ms/1000)%60,math.floor(ms)%1000)
end
local function safe_call(fn,...)
  local args=table.pack(...)
  local failed=false
  local function protect(f,...)
    local r=table.pack(pcall(f,...))
    if failed then error('track script instruction limit exceeded',0) end
    return table.unpack(r,1,r.n)
  end
  local budget=5000000
  debug.sethook(function()
    budget=budget-10000
    if budget<=0 then failed=true;error('track script instruction limit exceeded',0) end
  end,'',10000)
  local ok,msg=pcall(fn,protect,table.unpack(args,1,args.n))
  debug.sethook()
  if not ok then return tostring(msg) end
end
local function install(id,sources,entry)
  local callbacks = {}
  local app = {script={}, car=car, sim=sim, vec3=vec, math={}, string={}, table={},
               assert=assert,error=error,ipairs=ipairs,pairs=pairs,next=next,select=select,
               tonumber=tonumber,tostring=tostring,type=type,unpack=table.unpack}
  for name,lib in pairs({math=math,string=string,table=table}) do
    for key,value in pairs(lib) do app[name][key]=value end
  end
  local ac={}
  app._G=app
  app.ac=ac
  app.ui={KeyIndex={Control=17, Shift=16, H=72, L=76}}
  app.os={time=function() return epoch+math.floor(car.timestamp/1000) end,
          clock=function() return car.timestamp/1000 end}
  app.math.atan2 = math.atan
  ac.getCarID=function() return car_id end
  ac.getTrackID=function() return track_id end
  ac.getCar=function(i) if i==0 then return car end end
  ac.getSim=function() return sim end
  ac.getCarColliders=function() return geometry.boxes end
  ac.isKeyDown=function() return false end
  ac.isKeyPressed=ac.isKeyDown
  ac.lapTimeToString=lap_string
  ac.log=function(text)
    local last=changes.penalties[#changes.penalties]
    if last and not last.reason and last.delta>0 then last.reason=tostring(text):sub(1,500) end
  end
  ac.warn=ac.log
  ac.setMessage=function(title,text)
    changes.message={tostring(title or ''),tostring(text or '')}
    ac.log((title or '')..' '..(text or ''))
  end
  ac.store=function(key,value)
    assert(type(key)=='string','expected storage key')
    local old = shared[key]
    if key:match('[^.:/]+$')=='currentPenaltySeconds' and type(value)=='number' then
      local delta=value-(tonumber(old) or 0)
      if delta~=0 then table.insert(changes.penalties,{key=key,delta=delta}) end
    end
    shared[key]=value
    changes.values[key]=value
    changes.removed[key]=value==nil
  end
  ac.load=function(key) return shared[key] end
  ac.storage=function(first,second)
    if type(first)=='table' then
      local prefix=second or ''
      return setmetatable({}, {__index=function(_,key)
        local value=stored[prefix..key]
        if value==nil then return first[key] end
        return value
      end,__newindex=function(_,key,value) stored[prefix..key]=value end})
    end
    return {get=function()
      if stored[first]==nil then return second end
      return stored[first]
    end,set=function(_,value) stored[first]=value end}
  end
  local function listen(kind,cb)
    callbacks[kind]=callbacks[kind] or {}
    table.insert(callbacks[kind],cb)
  end
  ac.onLapCompleted=function(i,cb) if i==0 then listen('lap',cb) end end
  ac.onSessionStart=function(cb) listen('start',cb) end
  ac.onCarJumped=function(i,cb) if i==0 then listen('jump',cb) end end
  ac.onRelease=function(cb) listen('release',cb) end
  local function serialize(v, seen)
    if type(v)=='string' then return string.format('%q',v) end
    if type(v)=='number' then
      if v==math.huge then return 'inf' end
      if v==-math.huge then return '-inf' end
      return string.format('%.17g',v)
    end
    if type(v)=='boolean' or v==nil then return tostring(v) end
    assert(type(v)=='table' and not seen[v],'unsupported track storage value')
    seen[v]=true
    local fields={}
    for k,value in pairs(v) do
      assert(type(k)=='number' or type(k)=='string','unsupported track storage key')
      fields[#fields+1]='['..serialize(k,seen)..']='..serialize(value,seen)
    end
    seen[v]=nil
    table.sort(fields)
    return '{'..table.concat(fields,',')..'}'
  end
  app.stringify=setmetatable({parse=function(s)
    local read=assert(load('return '..s,'track storage','t',{inf=math.huge}))
    return read()
  end}, {__call=function(_,value) return serialize(value,{}) end})
  app.render={createRay=function(o,d,n) return {carCollider=function(_,i)
    if i~=0 then return -1 end
    return raycast(o.x,o.y,o.z,d.x,d.y,d.z,n)
  end} end}
  local modules,loading={},{}
  function app.require(name)
    if modules[name]~=nil then return modules[name] end
    assert(not loading[name],'circular track module: '..name)
    local source=assert(sources[name],'missing track module: '..name)
    loading[name]=true
    local result=assert(load(source,'@'..name..'.lua','t',app))()
    modules[name]=result==nil or result
    loading[name]=nil
    return modules[name]
  end
  local err=safe_call(function(protect)
    app.pcall=protect
    app.require(entry)
  end)
  if err then return err end
  scripts[id]={app=app,callbacks=callbacks}
end
local function dispatch(op,frame,dt)
  changes={values={},removed={},errors={},penalties={}}
  if op=='install' then
    local err=install(frame.id,frame.sources,frame.entry)
    if err then changes.errors[frame.id]=err end
    return changes
  end
  if frame then
    car.position,car.timestamp,car.speedKmh=frame.position,frame.time*1000,frame.speed
    car.ballast=frame.ballast
    car.transform.position=frame.chassis
    car.look,car.side,car.up=frame.look,frame.side,frame.up
    car.lapCount=frame.number
    car.isLapValid=frame.valid
    if op=='lap' then car.previousLapTimeMs=frame.raw;car.isLastLapValid=frame.valid end
    for i,w in ipairs(geometry.wheels) do
      local sn,cs=math.sin(frame.steering[i]),math.cos(frame.steering[i])
      local s,f=car.side,car.look
      car.wheels[i-1]={position=frame.hubs[i] or to_world(w.position),suspensionTravel=frame.travel[i],
                       surfaceSectionIndex=frame.sections[i],look=vec(cs*f.x+sn*s.x,cs*f.y+sn*s.y,cs*f.z+sn*s.z),
                       tyreRadius=w.radius,tyreWidth=w.width}
    end
  end
  for i=1,#geometry.scripts do
    local id=geometry.scripts[i]
    local s=scripts[id]
    if s then
      local err=safe_call(function(protect)
        s.app.pcall=protect
        if op=='update' then
          if s.app.script.update then s.app.script.update(dt) end
        else
          for _,callback in ipairs(s.callbacks[op] or {}) do
            if op=='lap' then callback(0,frame.raw,frame.valid,0,frame.number) else callback() end
          end
        end
      end)
      if err then changes.errors[id]=err;scripts[id]=nil end
    end
  end
  return changes
end
return dispatch
