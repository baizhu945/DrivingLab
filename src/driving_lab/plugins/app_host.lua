-- Each instance has its own API namespace, module cache and callbacks.
local host, entry, carID, carName, documents = ...
local env, script, car, sim = {}, {}, {}, {dt=0, isLive=true}
car.wheels = {}
for i=0,3 do car.wheels[i] = {} end
local subscriptions, releases, loaded, loading = {}, {}, {}, {}
local handles = setmetatable({}, {__mode='k'})

local function call(name, ...)
  local value, err = host[name](...)
  if err then error(err, 2) end
  return value
end
local function readText(path)
  return call('read', path)
end

local ac = {FolderID={ACDocuments=1, ContentCars=2, ScriptOrigin=3}}
function ac.getFolder(id)
  if id == ac.FolderID.ACDocuments then return documents end
  if id == ac.FolderID.ContentCars then return '/cars' end
  if id == ac.FolderID.ScriptOrigin then return '/app' end
  error('unsupported folder ID: '..tostring(id))
end
function ac.getCar(index) if index==0 then return car end end
function ac.getSim() return sim end
function ac.getWindVelocity() return sim.windVelocity end
function ac.getCarID(index) if index==0 then return carID end end
function ac.getCarName(index) if index==0 then return carName end end
function ac.readDataFile(name)
  if name:sub(1,1)~='/' then name='/cars/'..carID..'/data/'..name end
  return readText(name)
end
function ac.log(value) call('log', tostring(value)) end
function ac.setMessage(title, body) call('message', tostring(title), tostring(body or '')) end
function ac.onSharedEvent(name, fn)
  assert(type(name)=='string' and type(fn)=='function','expected event name and callback')
  local group=subscriptions[name] or {}
  subscriptions[name]=group
  group[#group+1]=fn
  return function()
    for i,v in ipairs(group) do if v==fn then table.remove(group,i); return end end
  end
end
function ac.onRelease(fn)
  assert(type(fn)=='function', 'expected release callback')
  releases[#releases+1]=fn
end

local files={}
files.load=readText
function files.exists(path) return call('exists',path) end
function files.dirExists(path) return call('is_dir',path) end
function files.createDir(path) return call('mkdir',path) end
function files.move(src,dst,overwrite) return call('move',src,dst,overwrite or false) end
function files.scanDir(path, pattern, callback)
  local paths=call('scan',path,pattern)
  for _,row in ipairs(paths) do
    callback(row.name, {isDirectory=row.dir,isReparsePoint=row.link})
  end
end
function files.open(path,mode)
  local allowed, err = host.file_path(path,mode or 'r')
  if not allowed then return nil, err end
  local file,reason=io.open(allowed,mode or 'r')
  if file then handles[file]=true end
  return file,reason
end

local ui = {TabBarFlags={IntegratedTabs=0},Font={Main=0}}
local windows, window, rows, action, input, group, scope, occurrences
local function widget(kind,label)
  assert(rows, 'ui methods require a window callback')
  assert(#rows<1000, 'too many app widgets')
  label=tostring(label or '')
  local base=(scope or '')..'/'..kind..'/'..label
  occurrences[base]=(occurrences[base] or 0)+1
  local row={kind=kind, label=label, id=base..'/'..occurrences[base]}
  rows[#rows+1]=row
  return row
end
function ui.header(t) widget('header',t) end
function ui.text(t) widget('text',t) end
function ui.textWrapped(t) widget('wrapped',t) end
function ui.button(label) return widget('button',label).id==action end
function ui.inputText(label,value)
  local row=widget('input',label)
  row.value=input[row.id] or value or ''
  return row.value
end
function ui.tabBar(label,flags,fn)
  if type(flags)=='function' then fn=flags end
  local prev=group
  group=(scope or '')..'/'..label
  fn()
  group=prev
end
function ui.tabItem(label,fn)
  local row=widget('tab',label)
  local tabGroup=assert(group, 'tabItem must be inside tabBar')
  row.group=tabGroup
  window.tabs[row.id]=tabGroup
  if not window.selected[tabGroup] then window.selected[tabGroup]=row.id end
  row.active=window.selected[tabGroup]==row.id
  if row.active then
    local prev=scope
    scope=row.id
    fn()
    scope=prev
  end
end
function ui.pushFont() end
function ui.popFont() end
function ui.offsetCursorY() end

env.ac, env.ui, env.script, env.io = ac, ui, script, files
env.JSON={
  stringify=function(v) return call('encode',v) end,
  parse=function(v) return call('decode',v) end
}
env.os={clock=os.clock, preciseClock=function() return call('clock') end,
  date=os.date, time=os.time, difftime=os.difftime,
  getenv=function(name) if name=='USERNAME' then return 'Player' end end}
env.vec2=function(x,y) return {x=x or 0,y=y or 0} end
env.vec3=function(x,y,z) return {x=x or 0,y=y or 0,z=z or 0} end
for _,name in ipairs({'assert','error','ipairs','pairs','next','select','rawget','rawset',
                       'rawequal','tostring','tonumber','type'}) do env[name]=_G[name] end
for name,lib in pairs({string=string,table=table,math=math,utf8=utf8}) do
  local copy={}
  for k,v in pairs(lib) do copy[k]=v end
  env[name]=copy
end
env.math.atan2=math.atan
env.math.pow=function(a,b) return a^b end
env.unpack=table.unpack
env.setmetatable=function(value, methods)
  if methods then
    assert(not rawget(methods,'__gc') and not rawget(methods,'__close'),
           'app module finalizers are unsupported')
  end
  return setmetatable(value,methods)
end
env._G=env

local expired=false
env.pcall=function(fn,...)
  local result=table.pack(pcall(fn,...))
  if expired then error('app callback time limit exceeded',0) end
  return table.unpack(result,1,result.n)
end
function env.require(id)
  assert(type(id)=='string' and id:match('^[%w_][%w_%.%-/]*$') and
         not id:find('..',1,true), 'invalid app module name')
  if loaded[id]~=nil then return loaded[id] end
  assert(not loading[id], 'circular app module: '..id)
  loading[id]=true
  local path='/app/'..id:gsub('%.','/')..'.lua'
  local source=readText(path)
  local result=assert(load(source,'@'..path,'t',env))()
  loading[id]=nil
  if result==nil then result=true end
  loaded[id]=result
  return result
end
windows={}
local actions={}
local function frame(dt, fields)
  sim.dt=dt
  if fields then
    for k,v in pairs(fields) do
      if k~='wheels' and k~='weather' then car[k]=v end
    end
    for k,v in pairs(fields.weather) do sim[k]=v end
    for i=0,3 do
      for k,v in pairs(fields.wheels[i]) do car.wheels[i][k]=v end
    end
  end
  env.car=car
end
function actions.init(fields)
  frame(0,fields)
  local source=readText('/app/'..entry)
  assert(load(source,'@'..entry,'t',env))()
end
function actions.update(dt,fields,events)
  frame(dt,fields)
  for _,event in ipairs(events) do
    for _,callback in ipairs(subscriptions[event.name] or {}) do callback(event.payload,carID,'car_script',0) end
  end
  if script.update then script.update(dt) end
end
function actions.window(name,dt,click,inputs)
  local fn=assert(script[name], 'missing window callback: '..name)
  window=windows[name] or {selected={},tabs={}}
  windows[name]=window
  if click and window.tabs[click] then window.selected[window.tabs[click]]=click end
  rows,action,input,group,scope,occurrences={},click,inputs,nil,'',{}
  fn(dt)
  local result=rows
  rows,action,input,occurrences=nil,nil,nil,nil
  return result
end
function actions.release()
  for _,fn in ipairs(releases) do fn() end
end
local function guarded(name,...)
  expired=false
  local deadline=os.clock()+(name=='release' and 4 or 1.5)
  debug.sethook(function()
    if os.clock()>deadline then expired=true; error('app callback time limit exceeded',0) end
  end,'',15000)
  local ok,result=pcall(actions[name],...)
  debug.sethook()
  if name=='release' then
    for file in pairs(handles) do if io.type(file)=='file' then pcall(file.close,file) end end
  end
  if not ok then error(tostring(result),0) end
  return result
end
return guarded
