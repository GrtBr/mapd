package maps

import (
	"testing"

	"capnproto.org/go/capnp/v3"

	"pfeifer.dev/mapd/cereal/offline"
	m "pfeifer.dev/mapd/math"
)

type fixtureNode struct {
	lat, lon  float64
	hazard    string
	curvature float64
}

type fixtureWay struct {
	name, ref, highway string
	lanes              uint8
	oneWay             bool
	maxSpeed           float64
	hazard             string
	box                [4]float64 // minLat, minLon, maxLat, maxLon
	nodes              []fixtureNode
}

// sharedRouteFixture is one junction from the deployed tiles: every way with an
// endpoint at the junction, in tile order (tile order decides today's ties).
type sharedRouteFixture struct {
	name      string
	tile      string
	box       [4]float64
	overlap   float64
	current   int  // index into ways of the way the car is on
	isForward bool // direction of travel along `current`
	wantOld   int  // what 07ea8db picks (the bug): a sharp turn onto a stop
	wantNew   int  // the straight continuation
	ways      []fixtureWay
}

func buildOffline(t *testing.T, box [4]float64, overlap float64, ways []fixtureWay) Offline {
	t.Helper()
	_, seg, err := capnp.NewMessage(capnp.SingleSegment(nil))
	if err != nil {
		t.Fatal(err)
	}
	root, err := offline.NewRootOffline(seg)
	if err != nil {
		t.Fatal(err)
	}
	root.SetMinLat(box[0])
	root.SetMinLon(box[1])
	root.SetMaxLat(box[2])
	root.SetMaxLon(box[3])
	root.SetOverlap(overlap)
	wl, err := root.NewWays(int32(len(ways)))
	if err != nil {
		t.Fatal(err)
	}
	for i, fw := range ways {
		w := wl.At(i)
		must(t, w.SetName(fw.name))
		must(t, w.SetRef(fw.ref))
		must(t, w.SetHighway(fw.highway))
		must(t, w.SetHazard(fw.hazard))
		w.SetLanes(fw.lanes)
		w.SetOneWay(fw.oneWay)
		w.SetMaxSpeed(fw.maxSpeed)
		w.SetMinLat(fw.box[0])
		w.SetMinLon(fw.box[1])
		w.SetMaxLat(fw.box[2])
		w.SetMaxLon(fw.box[3])
		nl, err := w.NewNodes(int32(len(fw.nodes)))
		if err != nil {
			t.Fatal(err)
		}
		for j, fn := range fw.nodes {
			n := nl.At(j)
			n.SetLatitude(fn.lat)
			n.SetLongitude(fn.lon)
			must(t, n.SetHazard(fn.hazard))
			n.SetCurvature(fn.curvature)
		}
	}
	return Offline{Loaded: true, offline: root}
}

func must(t *testing.T, err error) {
	t.Helper()
	if err != nil {
		t.Fatal(err)
	}
}

func wayIndex(ways []Way, w Way) int {
	b := w.Box()
	for i := range ways {
		if ways[i].Box() == b {
			return i
		}
	}
	return -1
}

func describe(f sharedRouteFixture, i int) string {
	if i < 0 || i >= len(f.ways) {
		return "none"
	}
	return f.ways[i].ref + " (" + f.ways[i].highway + ")"
}

// TestNextWaySharedRouteGoesStraight replays NextWay at real shared-route
// splits (FINDINGS §76). At 07ea8db each picks the side road's sharp turn onto
// its stop node; the fix must pick the straight continuation instead.
func TestNextWaySharedRouteGoesStraight(t *testing.T) {
	for _, f := range sharedRouteFixtures {
		t.Run(f.name, func(t *testing.T) {
			o := buildOffline(t, f.box, f.overlap, f.ways)
			ways := o.Ways()
			cur := ways[f.current]
			res, err := cur.NextWay(&o, f.isForward)
			if err != nil {
				t.Fatal(err)
			}
			got := wayIndex(ways, res.Way)
			if got != f.wantNew {
				t.Errorf("%s: NextWay from %s picked %s (fixture way %d), want %s (way %d); the bug picks way %d",
					f.tile, describe(f, f.current), describe(f, got), got, describe(f, f.wantNew), f.wantNew, f.wantOld)
			}
		})
	}
}

// Synthetic junction at (-34, 20): approach from the west, a straight leg east,
// a 90 deg leg north, a 135 deg leg north-west-ish.
var (
	junction = m.NewPosition(-34.0, 20.0)
	westNode = m.NewPosition(-34.0, 19.9998)
)

func legWay(t *testing.T, ref string, to m.Position) []fixtureWay {
	return []fixtureWay{{
		ref: ref, highway: "secondary", lanes: 2,
		box: [4]float64{
			min(junction.Lat(), to.Lat()), min(junction.Lon(), to.Lon()),
			max(junction.Lat(), to.Lat()), max(junction.Lon(), to.Lon()),
		},
		nodes: []fixtureNode{{lat: junction.Lat(), lon: junction.Lon()}, {lat: to.Lat(), lon: to.Lon()}},
	}}
}

func legs(t *testing.T, refs []string, tos []m.Position) []Way {
	fws := []fixtureWay{}
	for i := range refs {
		fws = append(fws, legWay(t, refs[i], tos[i])...)
	}
	o := buildOffline(t, [4]float64{-34.25, 19.75, -33.75, 20.25}, 0.01, fws)
	return o.Ways()
}

func refsOf(ws []Way) []string {
	out := []string{}
	for _, w := range ws {
		out = append(out, w.WayRef())
	}
	return out
}

func TestPreferStraightOnSharedRoute(t *testing.T) {
	east := m.NewPosition(-34.0, 20.0002)
	north := m.NewPosition(-33.9998, 20.0)
	nw := m.NewPosition(-33.9998, 19.9998)

	cases := []struct {
		name   string
		curRef string
		refs   []string
		tos    []m.Position
		want   []string
	}{
		{"current multi-route: sharp leg dropped", "N2;R43", []string{"R43", "N2"}, []m.Position{north, east}, []string{"N2"}},
		{"candidate multi-route: sharp leg dropped", "R717", []string{"R717;R704", "R717;R704"}, []m.Position{north, east}, []string{"R717;R704"}},
		{"single routes both sides: untouched", "N2", []string{"R43", "N2"}, []m.Position{north, east}, []string{"R43", "N2"}},
		{"no straight option: untouched", "N2;R43", []string{"R43", "N2"}, []m.Position{north, nw}, []string{"R43", "N2"}},
		{"single candidate: untouched", "N2;R43", []string{"R43"}, []m.Position{north}, []string{"R43"}},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			got := refsOf(preferStraightOnSharedRoute(legs(t, c.refs, c.tos), c.curRef, junction, westNode))
			if len(got) != len(c.want) {
				t.Fatalf("got %v, want %v", got, c.want)
			}
			for i := range got {
				if got[i] != c.want[i] {
					t.Fatalf("got %v, want %v", got, c.want)
				}
			}
		})
	}
}

func TestTurnDeg(t *testing.T) {
	ws := legs(t, []string{"a", "b", "c"}, []m.Position{
		m.NewPosition(-34.0, 20.0002),  // straight on
		m.NewPosition(-33.9998, 20.0),  // left 90
		m.NewPosition(-34.0, 19.99999), // back the way we came
	})
	for i, want := range []float64{0, 90, 180} {
		got := turnDeg(westNode, junction, ws[i])
		if got < want-2 || got > want+2 {
			t.Errorf("leg %d: turnDeg = %.1f, want %.0f", i, got, want)
		}
	}
}
