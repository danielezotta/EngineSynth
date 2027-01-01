-- The cars the app has a preset for: keep in sync with CARS in EngineSynthAC.py.
local cars = {
  actk_lancia_stratos_gr4 = true,
  ford_escort_wrc_by_jlr = true,
  grb_lancia_037 = true,
  ks_abarth_595ss = true,
  ks_abarth_595ss_s1 = true,
  ks_abarth_595ss_s2 = true,
  ks_audi_r8_plus = true,
  lf_skoda_fabia_rs_rally2 = true,
  ['toyota_yaris_gr_rally 2'] = true,
}
-- Keep this layout in sync with CspFrame in CspTelemetry.h.
local page = ac.writeMemoryMappedFile('EngineSynthAC_CSP_v2', [[
  int sequence, audioAck;
  int enabled, replay, paused, cameraType, role, gear;
  float time, rpm, gas, brake, clutch, handbrake, speed, ground;
  float carPos[3], carForward[3], carUp[3], micPos[3], micForward[3], micUp[3];
  float volume, levels[8], highCut, bright;
  float outputDb, shares[8];
]])
-- The equalizer, in % (Volume and Exhaust: keep the defaults in sync with Companion.cpp). Saved by CSP between sessions.
local defaults = {
  volume = 180, exhaust = 140, intake = 100, turbo = 100, mechanical = 100, gearbox = 100, ancillaries = 100,
  brakes = 100, road = 100, highCut = 100, brightness = 100,
}
local settings = ac.storage(defaults, 'eq.')
-- In the page's order.
local sources = {
  { 'exhaust', 'Exhaust' }, { 'intake', 'Intake' }, { 'turbo', 'Turbo' }, { 'mechanical', 'Mechanical' },
  { 'gearbox', 'Gearbox' }, { 'ancillaries', 'Ancillaries' }, { 'brakes', 'Brakes' }, { 'road', 'Road (tyres)' },
}
local previousVolume
local lastAck = page.audioAck
local lastAckTime = -1
local sequence = math.floor(page.sequence / 2) * 2
local active = false

local function restoreStock()
  if previousVolume ~= nil then
    if ac.getAudioVolume('engine', 0) == 0 then
      ac.setAudioVolume('engine', previousVolume, 0)
    end
    previousVolume = nil
  end
end

local function stockVolume(ready)
  if not ready then
    restoreStock()
    return
  end
  local current = ac.getAudioVolume('engine', 0)
  if current > 0 then
    previousVolume = current
    ac.setAudioVolume('engine', 0, 0)
  end
end

local function put(dst, value)
  dst[0], dst[1], dst[2] = value.x, value.y, value.z
end

local function cameraInfo(sim, car)
  local mode, variant, role = sim.cameraMode, 0, 5
  if mode == ac.CameraMode.Drivable then
    variant = sim.driveableCameraMode
    if sim.focusedCar == 0 then
      if variant == ac.DrivableCamera.Dash then role = 1 end
      if variant == ac.DrivableCamera.Bonnet then role = 3 end
      if variant == ac.DrivableCamera.Bumper then role = 4 end
    end
  elseif mode == ac.CameraMode.Car then
    variant = sim.carCameraIndex
    if sim.focusedCar == 0 and car.useInternalAudio then role = 2 end
  elseif mode == ac.CameraMode.Cockpit and sim.focusedCar == 0 then
    role = 1
  end
  return mode * 1024 + variant, role
end

function script.update()
  local sim = ac.getSim()
  local car = ac.getCar(0)
  active = car ~= nil and cars[ac.getCarID(0):lower()] and
    not sim.isInMainMenu and (sim.isSessionStarted or sim.isReplayActive)

  local now, ack = os.preciseClock(), page.audioAck
  if ack ~= lastAck then
    lastAck = ack
    lastAckTime = now
  end
  stockVolume(active and ack ~= 0 and now - lastAckTime < 0.35)

  page.sequence = sequence + 1
  page.volume = settings.volume / 100
  for i = 1, #sources do page.levels[i - 1] = settings[sources[i][1]] / 100 end
  page.highCut, page.bright = settings.highCut / 100, settings.brightness / 100
  page.enabled = active and 1 or 0
  if active then
    page.replay = sim.isReplayActive and 1 or 0
    page.paused = (sim.isPaused or (sim.isReplayActive and sim.replayPlaybackRate <= 0)) and 1 or 0
    page.time = sim.isReplayActive and sim.replayCurrentFrame * sim.replayFrameMs / 1000 or 0
    page.cameraType, page.role = cameraInfo(sim, car)
    page.gear = car.gear + 1
    page.rpm, page.gas, page.brake = car.rpm, car.gas, car.brake
    -- CSP: 1 = pedal released, 0 = fully pressed (its docs call released "depressed"). The synth: 1 = pressed.
    page.clutch, page.handbrake, page.speed = 1 - car.clutch, car.handbrake, car.speedKmh
    put(page.carPos, car.position + car.look * car.driverEyesPosition.z)
    put(page.carForward, car.look)
    put(page.carUp, car.up)
    put(page.micPos, ac.getCameraPosition())
    put(page.micForward, ac.getCameraForward())
    put(page.micUp, ac.getCameraUp())
    local normalY = car.groundNormal.y
    page.ground = normalY > 0.25 and car.position.y - car.groundDistance / normalY or math.huge
  end
  sequence = (sequence + 2) % 2147483646
  if sequence == 0 then sequence = 2 end
  page.sequence = sequence
end

-- One setting: name, live share of the sound (sources only), slider, reset.
local function row(key, name, low, high, share)
  ui.alignTextToFramePadding()
  ui.text(name)
  if share then
    ui.sameLine(120)
    ui.progressBar(share, vec2(90, 0), string.format('%.0f%%', share * 100))
  end
  ui.sameLine(220)
  ui.setNextItemWidth(170)
  local value, changed = ui.slider('##' .. key, settings[key], low, high, '%.0f%%')
  if changed then
    settings[key] = math.min(math.max(math.floor(value / 5 + 0.5) * 5, low), high)
  end
  ui.sameLine(400)
  if ui.button('Reset##' .. key) then settings[key] = defaults[key] end
end

function script.windowMain()
  local playing = previousVolume ~= nil
  ui.text(playing and string.format('Synth playing: %.0f dB', page.outputDb) or
    (active and 'Start synth in the Engine Synth app' or 'No synth for this car'))
  row('volume', 'Volume', 0, 300)
  ui.separator()
  for i = 1, #sources do
    row(sources[i][1], sources[i][2], 0, 200, playing and page.shares[i - 1] or 0)
  end
  ui.separator()
  row('highCut', 'High cut (outside)', 25, 200)
  row('brightness', 'Brightness (outside)', 0, 300)
  if ui.button('Reset all') then
    for key, value in pairs(defaults) do settings[key] = value end
  end
end

ac.onRelease(function()
  restoreStock()
  page.enabled = 0
  page.sequence = 0
end)
