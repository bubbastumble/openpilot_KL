package main

import (
	"context"
	"math"
	"os"
	"path/filepath"
	"testing"
	"time"

	"capnproto.org/go/capnp/v3"
	"github.com/pfeiferj/gomsgq"
	"pfeifer.dev/mapd/cereal"
	"pfeifer.dev/mapd/cereal/custom"
	"pfeifer.dev/mapd/cereal/log"
	"pfeifer.dev/mapd/cereal/offline"
	"pfeifer.dev/mapd/maps"
	m "pfeifer.dev/mapd/math"
	ms "pfeifer.dev/mapd/settings"
)

func shadowOutput(t *testing.T, state *State, read func() (cereal.GpsSample, bool), load MapLoader, now time.Time) (log.Event, custom.MapdOut) {
	t.Helper()
	msg, err := shadowStep(state, read, load, now)
	if err != nil {
		t.Fatal(err)
	}
	raw, err := msg.Marshal()
	if err != nil {
		t.Fatal(err)
	}
	decoded, err := capnp.Unmarshal(raw)
	if err != nil {
		t.Fatal(err)
	}
	event, err := log.ReadRootEvent(decoded)
	if err != nil {
		t.Fatal(err)
	}
	out, err := event.MapdOut()
	if err != nil {
		t.Fatal(err)
	}
	return event, out
}

func TestShadowExplicitRootActualTileLoop(t *testing.T) {
	root := t.TempDir()
	defaultRoot := maps.DEFAULT_SETTINGS.OutputDirectory
	area := maps.Area{Box: m.Box{MinPos: m.NewPosition(35, -98), MaxPos: m.NewPosition(35.25, -97.75)}}
	path := maps.GenerateBoundsFileName(area, maps.OfflineSettings{OutputDirectory: root})
	if err := os.MkdirAll(filepath.Dir(path), 0755); err != nil {
		t.Fatal(err)
	}
	if err := os.WriteFile(path, diskTileBytes(t, 13), 0644); err != nil {
		t.Fatal(err)
	}
	state := State{ShadowOnly: true}
	state.Init()
	boot := uint64(10_100_000_000)
	state.bootNow = func() uint64 { return boot }
	load := func(pos m.Position) (maps.Offline, error) { return maps.FindWaysAroundPositionIn(pos, root) }
	sample := syntheticSample(t, cereal.GpsSourceExternal, 10_000_000_000, 1, true, true)
	event, out := shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 0))
	if !event.Valid() || out.SpeedLimit() != 13 || out.RoadStatus() != custom.MapdOut_SampleStatus_matchedLimit || out.ProducerSession() == 0 {
		t.Fatalf("shadow tile candidate missing: valid=%v status=%v limit=%f", event.Valid(), out.RoadStatus(), out.SpeedLimit())
	}
	if out.SuggestedSpeed() != 0 || out.SpeedLimitSuggestedSpeed() != 0 || out.SpeedLimitAccepted() || out.NextSpeedLimit() != 0 || out.NextHazardDistance() != 0 || out.NextAdvisorySpeed() != 0 || out.MapCurveSpeed() != 0 || out.VisionCurveSpeed() != 0 {
		t.Fatal("shadow published control-derived fields")
	}
	sample.SourceChanged, sample.NewFix = false, false
	_, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 1))
	if out.GpsMonoTime() != 10_000_000_000 || out.SpeedLimit() != 13 {
		t.Fatal("same-fix observation not retained")
	}
	boot = 10_600_000_000
	event, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 2))
	if event.Valid() || out.SpeedLimit() != 0 || out.WayId() != 0 {
		t.Fatal("expired fix retained candidate")
	}
	if _, _, err := shadowRoot([]string{"--offline-root", filepath.Join(root, "missing")}); err == nil {
		t.Fatal("missing root accepted")
	}
	if _, err := maps.AdmitSnapshot(context.Background(), maps.AdmitOptions{Root: root, Bounds: [4]float64{35, -98, 35.25, -97.75}, Overlap: .001,
		PBF: filepath.Join("testdata", "synthetic_snapshot.osm.pbf"), SourceRevision: "test", UpstreamRevision: "test", SourceDigest: "test"}); err != nil {
		t.Fatal(err)
	}
	if _, _, err := shadowRoot([]string{"--offline-root", root}); err != nil {
		t.Fatal(err)
	}
	if maps.DEFAULT_SETTINGS.OutputDirectory != defaultRoot {
		t.Fatal("shadow root changed the ordinary provider default")
	}
	link := filepath.Join(t.TempDir(), "tile-link")
	if err := os.Symlink(root, link); err != nil {
		t.Fatal(err)
	}
	if _, _, err := shadowRoot([]string{"--offline-root", link}); err == nil {
		t.Fatal("symlink root accepted")
	}
}

func TestShadowPumpPublishesActualSerializedStateAndStops(t *testing.T) {
	state := State{ShadowOnly: true}
	state.Init()
	state.bootNow = func() uint64 { return 10_100_000_000 }
	sample := syntheticSample(t, cereal.GpsSourceExternal, 10_000_000_000, 1, true, true)
	tile := syntheticTile(t, 12, true)
	ticks := make(chan time.Time)
	published := make(chan []byte, 1)
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		defer close(done)
		runShadowLoop(ctx, ticks, &state, func() (cereal.GpsSample, bool) { return sample, true },
			func(m.Position) (maps.Offline, error) { return tile, nil }, func(msg *capnp.Message) error {
				raw, err := msg.Marshal()
				if err == nil {
					published <- raw
				}
				return err
			})
	}()
	ticks <- time.Unix(0, 0)
	raw := <-published
	decoded, err := capnp.Unmarshal(raw)
	if err != nil {
		t.Fatal(err)
	}
	event, err := log.ReadRootEvent(decoded)
	if err != nil {
		t.Fatal(err)
	}
	out, err := event.MapdOut()
	if err != nil {
		t.Fatal(err)
	}
	if !event.Valid() || out.SpeedLimit() != 12 || out.SuggestedSpeed() != 0 || out.SpeedLimitAccepted() {
		t.Fatal("shadow pump serialized unexpected observation")
	}
	cancel()
	select {
	case <-done:
	case <-time.After(time.Second):
		t.Fatal("shadow pump did not stop")
	}
}

func TestPinnedSnapshotTileCorruptionClearsRunningShadow(t *testing.T) {
	root := t.TempDir()
	id, err := maps.AdmitSnapshot(context.Background(), maps.AdmitOptions{Root: root, Bounds: [4]float64{35, -98, 35.25, -97.75}, Overlap: .001,
		PBF: filepath.Join("testdata", "synthetic_snapshot.osm.pbf"), SourceRevision: "test", UpstreamRevision: "test", SourceDigest: "test"})
	if err != nil {
		t.Fatal(err)
	}
	dir, receipt, err := maps.ResolveSnapshot(root)
	if err != nil {
		t.Fatal(err)
	}
	state := State{ShadowOnly: true, SnapshotID: id}
	state.Init()
	boot := uint64(10_100_000_000)
	state.bootNow = func() uint64 { return boot }
	sample := syntheticSample(t, cereal.GpsSourceExternal, 10_000_000_000, 1, true, true)
	load := maps.SnapshotLoader(dir, receipt)
	event, out := shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 1))
	if !event.Valid() || out.SpeedLimit() <= 0 {
		t.Fatal("admitted synthetic tile did not produce diagnostic candidate")
	}
	path := filepath.Join(dir, receipt.Tiles[0].Path)
	if err := os.WriteFile(path, []byte("corrupt"), 0600); err != nil {
		t.Fatal(err)
	}
	boot += 50_000_000
	sample.NewFix, sample.SourceChanged = false, false
	event, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 2))
	if event.Valid() || out.SpeedLimit() != 0 || out.WayId() != 0 || state.Data.Loaded {
		t.Fatal("changed pinned tile retained road evidence")
	}
}

func TestShadowFreshBundledDefaultsAndParallelAmbiguity(t *testing.T) {
	prior := ms.Settings
	defer func() { ms.Settings = prior }()
	ms.Settings = ms.MapdSettings{}
	if err := initShadowDefaults(); err != nil {
		t.Fatal(err)
	}
	if ms.Settings.DefaultLaneWidth != 3.7 || ms.Settings.SubscriberSettings.ShadowGpsLocation || ms.Settings.SubscriberSettings.ShadowGpsLocationExternal {
		t.Fatalf("wrong bundled shadow defaults: width=%f", ms.Settings.DefaultLaneWidth)
	}
	local := syntheticWay{1, 8, 35.1, -97.9, 35.2, -97.9, false, 2}
	parallel := syntheticWay{2, 30, 35.1, -97.8999, 35.2, -97.8999, false, 6}
	for _, tc := range []struct {
		name string
		ways []syntheticWay
		want custom.MapdOut_SampleStatus
	}{
		{"unique", []syntheticWay{local}, custom.MapdOut_SampleStatus_matchedLimit},
		{"parallel", []syntheticWay{local, parallel}, custom.MapdOut_SampleStatus_unknown},
	} {
		t.Run(tc.name, func(t *testing.T) {
			state := State{ShadowOnly: true}
			state.Init()
			state.bootNow = func() uint64 { return 10_100_000_000 }
			tile := packedRoadTile(t, tc.ways)
			sample := syntheticSample(t, cereal.GpsSourceExternal, 10_000_000_000, 1, true, true)
			_, out := shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true },
				func(m.Position) (maps.Offline, error) { return tile, nil }, time.Unix(0, 0))
			if out.RoadStatus() != tc.want {
				t.Fatalf("shadow matcher status %v, want %v", out.RoadStatus(), tc.want)
			}
			if tc.name == "unique" && out.EstimatedRoadWidth() != 7.4 {
				t.Fatalf("bundled lane width not used: %f", out.EstimatedRoadWidth())
			}
			if out.VisionCurveSpeed() != 0 || out.SuggestedSpeed() != 0 || out.SpeedLimitAccepted() || out.MapCurveSpeed() != 0 {
				t.Fatalf("shadow published unexpected control/curve fields: vision=%f suggested=%f accepted=%v mapCurve=%f",
					out.VisionCurveSpeed(), out.SuggestedSpeed(), out.SpeedLimitAccepted(), out.MapCurveSpeed())
			}
		})
	}
}

func curvedRoadTile(t *testing.T) maps.Offline {
	t.Helper()
	msg, seg, err := capnp.NewMessage(capnp.SingleSegment(nil))
	if err != nil {
		t.Fatal(err)
	}
	tile, err := offline.NewRootOffline(seg)
	if err != nil {
		t.Fatal(err)
	}
	tile.SetMinLat(35)
	tile.SetMaxLat(35.25)
	tile.SetMinLon(-98)
	tile.SetMaxLon(-97.75)
	ways, err := tile.NewWays(1)
	if err != nil {
		t.Fatal(err)
	}
	w := ways.At(0)
	w.SetId(99)
	w.SetMaxSpeed(25)
	w.SetMinLat(35.14)
	w.SetMaxLat(35.16)
	w.SetMinLon(-97.91)
	w.SetMaxLon(-97.89)
	// Heading north from (35.15, -97.90), then bending right on a ~60 m radius arc ~80 m ahead.
	pts := [][2]float64{
		{35.1495, -97.9000},
		{35.1500, -97.9000},
		{35.1505, -97.9000},
		{35.15075, -97.89995},
		{35.15095, -97.89980},
		{35.15110, -97.89955},
		{35.15115, -97.89925},
		{35.15110, -97.89895},
	}
	nodes, err := w.NewNodes(int32(len(pts)))
	if err != nil {
		t.Fatal(err)
	}
	for i, pt := range pts {
		nodes.At(i).SetLatitude(pt[0])
		nodes.At(i).SetLongitude(pt[1])
	}
	data, err := msg.MarshalPacked()
	if err != nil {
		t.Fatal(err)
	}
	parsed := maps.ReadOffline(data)
	if !parsed.Loaded {
		t.Fatal("curved synthetic tile rejected")
	}
	return parsed
}

func TestShadowComputesMapCurveSpeedAndClearsOnLossOrExpiry(t *testing.T) {
	prior := ms.Settings
	defer func() { ms.Settings = prior }()
	if err := initShadowDefaults(); err != nil {
		t.Fatal(err)
	}
	tile := curvedRoadTile(t)
	load := func(m.Position) (maps.Offline, error) { return tile, nil }
	state := State{ShadowOnly: true}
	state.Init()
	boot := uint64(20_100_000_000)
	state.bootNow = func() uint64 { return boot }

	sample := syntheticSample(t, cereal.GpsSourceExternal, 20_000_000_000, 1, true, true)
	sample.Location.SetSpeed(25.0)
	event, out := shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return sample, true }, load, time.Unix(0, 0))
	if !event.Valid() || out.RoadStatus() != custom.MapdOut_SampleStatus_matchedLimit {
		t.Fatalf("curved road did not match: valid=%v status=%v", event.Valid(), out.RoadStatus())
	}
	if out.MapCurveSpeed() <= 0 || out.MapCurveSpeed() >= 25.0 {
		t.Fatalf("shadow mapCurveSpeed not published for upcoming curve: %f", out.MapCurveSpeed())
	}
	if state.Car.VEgo != 25.0 || state.Car.AEgo != 0 {
		t.Fatalf("shadow car state mismatch: vEgo=%f aEgo=%f", state.Car.VEgo, state.Car.AEgo)
	}
	if out.VisionCurveSpeed() != 0 || out.SuggestedSpeed() != 0 || out.SpeedLimitSuggestedSpeed() != 0 || out.SpeedLimitAccepted() || out.NextHazardDistance() != 0 || out.NextAdvisorySpeed() != 0 {
		t.Fatal("shadow published non-map-curve control fields")
	}

	// Non-finite / negative GPS speed sanitizes VEgo to 0 without emitting NaN.
	badSpeed := syntheticSample(t, cereal.GpsSourceExternal, 20_100_000_000, 1, false, true)
	badSpeed.Location.SetSpeed(float32(math.NaN()))
	boot = 20_200_000_000
	_, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return badSpeed, true }, load, time.Unix(0, 1))
	if state.Car.VEgo != 0 || state.Car.AEgo != 0 || math.IsNaN(float64(out.MapCurveSpeed())) || math.IsInf(float64(out.MapCurveSpeed()), 0) {
		t.Fatalf("non-finite GPS speed leaked into shadow state: vEgo=%f aEgo=%f mapCurve=%f", state.Car.VEgo, state.Car.AEgo, out.MapCurveSpeed())
	}

	// Re-establish curve speed, then expire GPS TTL -> must clear completely.
	fresh := syntheticSample(t, cereal.GpsSourceExternal, 20_200_000_000, 1, false, true)
	fresh.Location.SetSpeed(25.0)
	boot = 20_300_000_000
	_, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return fresh, true }, load, time.Unix(0, 2))
	if out.MapCurveSpeed() <= 0 {
		t.Fatalf("expected active mapCurveSpeed before expiry, got %f", out.MapCurveSpeed())
	}
	boot = 20_800_000_000
	event, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return fresh, true }, load, time.Unix(0, 3))
	if event.Valid() || out.MapCurveSpeed() != 0 || state.MapCurveSpeed != 0 || len(state.TargetVelocities) != 0 || len(state.Curvatures) != 0 || len(state.NextWays) != 0 {
		t.Fatalf("expired GPS retained curve state: valid=%v outCurve=%f stateCurve=%f tv=%d", event.Valid(), out.MapCurveSpeed(), state.MapCurveSpeed, len(state.TargetVelocities))
	}

	// Re-establish curve speed, then move off the road -> noMatch must clear completely.
	fresh2 := syntheticSample(t, cereal.GpsSourceExternal, 20_800_000_000, 1, false, true)
	fresh2.Location.SetSpeed(25.0)
	boot = 20_900_000_000
	_, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return fresh2, true }, load, time.Unix(0, 4))
	if out.MapCurveSpeed() <= 0 {
		t.Fatalf("expected active mapCurveSpeed before road loss, got %f", out.MapCurveSpeed())
	}
	offRoad := syntheticSample(t, cereal.GpsSourceExternal, 20_900_000_000, 1, false, true)
	offRoad.Location.SetLongitude(-97.80)
	offRoad.Location.SetSpeed(25.0)
	boot = 21_000_000_000
	event, out = shadowOutput(t, &state, func() (cereal.GpsSample, bool) { return offRoad, true }, load, time.Unix(0, 5))
	if event.Valid() || out.RoadStatus() != custom.MapdOut_SampleStatus_noMatch || out.MapCurveSpeed() != 0 || state.MapCurveSpeed != 0 || len(state.TargetVelocities) != 0 || len(state.Curvatures) != 0 || len(state.NextWays) != 0 {
		t.Fatalf("road loss retained curve state: valid=%v status=%v outCurve=%f stateCurve=%f", event.Valid(), out.RoadStatus(), out.MapCurveSpeed(), state.MapCurveSpeed)
	}
}

func TestShadowIPCPathAndSizeIgnoreLegacyBootstrap(t *testing.T) {
	oldPrefix, oldUse, oldSize := gomsgq.OPENPILOT_PREFIX, gomsgq.USE_MSGQ_PREFIX, ms.ServiceQueueSize["mapdOut"]
	defer func() {
		gomsgq.OPENPILOT_PREFIX, gomsgq.USE_MSGQ_PREFIX = oldPrefix, oldUse
		ms.ServiceQueueSize["mapdOut"] = oldSize
	}()
	for _, tc := range []struct{ prefix, bootstrap string }{{"", ""}, {"private_fixture", "false"}} {
		t.Setenv("OPENPILOT_PREFIX", tc.prefix)
		t.Setenv("USE_MSGQ_PREFIX", tc.bootstrap)
		gomsgq.OPENPILOT_PREFIX = "stale_old_value"
		gomsgq.USE_MSGQ_PREFIX = "false"
		initShadowIPC()
		if !gomsgq.IsPrefixedMsgq() || gomsgq.OPENPILOT_PREFIX != tc.prefix || ms.GetSegmentSize("mapdOut") != ms.QUEUE_SIZE_SMALL || ms.GetSegmentSize("gpsLocation") != ms.QUEUE_SIZE_SMALL {
			t.Fatalf("shadow host IPC contract failed for prefix %q/bootstrap %q", tc.prefix, tc.bootstrap)
		}
	}
}
