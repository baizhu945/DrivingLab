-- Only audio-player controls and player-car state are exposed to these callbacks.
local source, filename = ...
local env, car, script, ui = {}, {}, {}, {}
local controls, rows, initialized = {}, {}, false
local function emit(player, action)
  assert(#rows < 128, 'too many media commands')
  rows[#rows+1]={id=player.id, action=action, source=player.source,
                 volume=player.volume, loop=player.loop}
end
local function make_player(_, source)
  assert(#controls < 32, 'too many media players')
  local p={id=#controls+1, volume=1, loop=false, active=false}
  controls[p.id]=p
  local api={}
  function api:setSource(path)
    assert(path==nil or (type(path)=='string' and #path<=1024), 'invalid media source')
    if p.active then self:stop() end
    p.source=path
    return self
  end
  function api:setLooping(value)
    p.loop=not not value
    if p.active then emit(p,'loop') end
    return self
  end
  function api:setVolume(value)
    assert(type(value)=='number' and value==value, 'invalid media volume')
    p.volume=math.min(1,math.max(0,value))
    if p.active then emit(p,'volume') end
    return self
  end
  function api:play()
    if p.source and p.source~='' then emit(p,'play'); p.active=true end
    return self
  end
  function api:stop()
    if p.active then emit(p,'stop'); p.active=false end
    return self
  end
  function api:volume() return p.volume end
  function api:looping() return p.loop end
  return api:setSource(source)
end
ui.MediaPlayer=setmetatable({supported=function() return true end},{__call=make_player})
for _,name in ipairs({'assert','error','ipairs','pairs','next','select','tonumber','tostring','type'}) do
  env[name]=_G[name]
end
for name,lib in pairs({math=math,table=table,string=string}) do
  env[name]={}
  for k,v in pairs(lib) do env[name][k]=v end
end
env._G, env.script, env.car, env.ui = env, script, car, ui
env.ac={getCar=function(index) if index==0 then return car end end,
        getAudioVolume=function() return 1 end}
local function step(frame,dt)
  for k,v in pairs(frame) do car[k]=v end
  rows={}
  if not initialized then
    assert(load(source,'@'..filename,'t',env))()
    initialized=true
  end
  local update=script.update or env.update
  if update then update(dt) end
  return rows
end
return function(frame,dt)
  debug.sethook(function() error('media script instruction limit exceeded',0) end,'',200000)
  local ok, result=pcall(step,frame,dt)
  debug.sethook()
  if not ok then error(result,0) end
  return result
end
