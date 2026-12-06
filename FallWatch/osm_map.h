// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  Offline OpenStreetMap data + "way home" routing
//
//  map.bin is produced on a PC by tools/make_map.py. It holds the roads around
//  home in local metres (x = east, y = north, origin = home) and, for every
//  road node, the next node on the shortest walking path to home
//  (a shortest-path tree computed on the PC). The watch only has to find the
//  nearest node and follow the "parent" links - no routing on the device.
//
//  File layout (little-endian):
//    Header  (32 bytes)  see MapHeader
//    Nodes   node_count x MapNode (12 bytes)
//    Ways    way_count  x { uint8 type, uint8 flags, uint16 n, n x uint32 node }
// ============================================================================
#pragma once
#include <Arduino.h>
#include <FS.h>
#include <math.h>

#pragma pack(push, 1)
struct MapHeader {
  char     magic[4];      // "WMAP"
  uint16_t version;       // 1
  uint16_t flags;
  int32_t  originLatE7;   // home latitude  * 1e7
  int32_t  originLonE7;   // home longitude * 1e7
  int32_t  homeNode;      // index of the road node closest to home
  uint32_t nodeCount;
  uint32_t wayCount;
  uint32_t refCount;      // total node references in all ways
};
struct MapNode {
  int16_t  x, y;          // metres east / north of origin
  int32_t  parent;        // next node toward home; -1 = home, -2 = unreachable
  uint32_t dist;          // walking distance to home in metres
};
#pragma pack(pop)
static_assert(sizeof(MapHeader) == 32, "MapHeader size");
static_assert(sizeof(MapNode) == 12, "MapNode size");

enum RoadType : uint8_t { ROAD_MAJOR = 0, ROAD_MINOR = 1, ROAD_PATH = 2 };

struct MapWay {
  uint8_t  type;
  uint16_t n;
  uint32_t first;                       // index into refs[]
  int16_t  minX, minY, maxX, maxY;      // bounding box for fast culling
};

// Local flat-earth projection around an origin (good to a few km).
struct LocalProjection {
  double lat0 = 0, lon0 = 0, cosLat0 = 1;
  bool valid = false;
  static constexpr double R = 6371000.0;
  void set(double lat, double lon) {
    lat0 = lat; lon0 = lon; cosLat0 = cos(lat * DEG_TO_RAD); valid = true;
  }
  void toXY(double lat, double lon, float& x, float& y) const {
    x = (float)((lon - lon0) * DEG_TO_RAD * R * cosLat0);
    y = (float)((lat - lat0) * DEG_TO_RAD * R);
  }
  void toLatLon(float x, float y, double& lat, double& lon) const {
    lat = lat0 + (y / R) * RAD_TO_DEG;
    lon = lon0 + (x / (R * cosLat0)) * RAD_TO_DEG;
  }
};

static void* bigAlloc(size_t bytes) {
  void* p = nullptr;
  if (psramFound()) p = ps_malloc(bytes);
  if (!p) p = malloc(bytes);
  return p;
}

class OsmMap {
 public:
  bool loaded = false;
  String error;
  MapHeader hdr{};
  MapNode*  nodes = nullptr;
  MapWay*   ways  = nullptr;
  uint32_t* refs  = nullptr;

  bool load(fs::FS& fs, const char* path) {
    unload();
    File f = fs.open(path, FILE_READ);
    if (!f) { error = "no map.bin"; return false; }
    if (f.read((uint8_t*)&hdr, sizeof(hdr)) != sizeof(hdr) ||
        memcmp(hdr.magic, "WMAP", 4) != 0 || hdr.version != 1) {
      error = "bad map header"; f.close(); return false;
    }
    uint64_t expected = sizeof(MapHeader) + uint64_t(hdr.nodeCount) * sizeof(MapNode)
        + uint64_t(hdr.wayCount) * 4 + uint64_t(hdr.refCount) * 4;
    if (!hdr.nodeCount || !hdr.wayCount || !hdr.refCount || expected != f.size() ||
        hdr.nodeCount > INT32_MAX || hdr.homeNode < 0 || uint32_t(hdr.homeNode) >= hdr.nodeCount ||
        hdr.originLatE7 < -900000000 || hdr.originLatE7 > 900000000 ||
        hdr.originLonE7 < -1800000000 || hdr.originLonE7 > 1800000000 ||
        uint64_t(hdr.wayCount) * sizeof(MapWay) > SIZE_MAX) {
      error = "invalid map dimensions"; f.close(); return false;
    }
    nodes = (MapNode*) bigAlloc(sizeof(MapNode) * (size_t)hdr.nodeCount);
    ways  = (MapWay*)  bigAlloc(sizeof(MapWay)  * (size_t)hdr.wayCount);
    refs  = (uint32_t*)bigAlloc(sizeof(uint32_t) * (size_t)hdr.refCount);
    if (!nodes || !ways || !refs) { error = "out of memory (enable PSRAM)"; f.close(); unload(); return false; }

    size_t nb = sizeof(MapNode) * (size_t)hdr.nodeCount;
    if (f.read((uint8_t*)nodes, nb) != nb) { error = "short node table"; f.close(); unload(); return false; }

    for (uint32_t i = 0; i < hdr.nodeCount; ++i) {
      int32_t parent = nodes[i].parent;
      if (parent < -2 || (parent >= 0 && uint32_t(parent) >= hdr.nodeCount) ||
          parent == int32_t(i) || (parent == -1 && i != uint32_t(hdr.homeNode)) ||
          (parent >= 0 && (nodes[parent].parent == -2 || nodes[parent].dist > nodes[i].dist))) {
        error = "invalid route parent"; f.close(); unload(); return false;
      }
    }
    if (nodes[hdr.homeNode].parent != -1) {
      error = "invalid home node"; f.close(); unload(); return false;
    }
    // Equal rounded distances are legal; explicitly detect cycles in parent chains.
    uint8_t* marks = (uint8_t*)calloc(hdr.nodeCount, 1);
    if (!marks) { error = "route validation memory"; f.close(); unload(); return false; }
    for (uint32_t i = 0; i < hdr.nodeCount; ++i) {
      int32_t cur = i;
      while (cur >= 0 && !marks[cur]) { marks[cur] = 1; cur = nodes[cur].parent; }
      if (cur >= 0 && marks[cur] == 1) {
        free(marks); error = "route cycle"; f.close(); unload(); return false;
      }
      cur = i;
      while (cur >= 0 && marks[cur] == 1) { marks[cur] = 2; cur = nodes[cur].parent; }
    }
    free(marks);
    uint32_t r = 0;
    for (uint32_t w = 0; w < hdr.wayCount; w++) {
      uint8_t h[4];
      if (f.read(h, 4) != 4) { error = "short way table"; f.close(); unload(); return false; }
      MapWay& mw = ways[w];
      mw.type = h[0];
      mw.n = (uint16_t)(h[2] | (h[3] << 8));
      mw.first = r;
      if (mw.type > ROAD_PATH || mw.n < 2 || mw.n > hdr.refCount - r) { error = "ref overflow"; f.close(); unload(); return false; }
      size_t bytes = sizeof(uint32_t) * mw.n;
      if (f.read((uint8_t*)&refs[r], bytes) != bytes) { error = "short refs"; f.close(); unload(); return false; }
      mw.minX = mw.minY = INT16_MAX;
      mw.maxX = mw.maxY = INT16_MIN;
      for (uint16_t i = 0; i < mw.n; i++) {
        uint32_t id = refs[r + i];
        if (id >= hdr.nodeCount) { error = "bad node ref"; f.close(); unload(); return false; }
        const MapNode& nd = nodes[id];
        if (nd.x < mw.minX) mw.minX = nd.x;
        if (nd.x > mw.maxX) mw.maxX = nd.x;
        if (nd.y < mw.minY) mw.minY = nd.y;
        if (nd.y > mw.maxY) mw.maxY = nd.y;
      }
      r += mw.n;
    }
    if (r != hdr.refCount) { error = "ref count mismatch"; f.close(); unload(); return false; }
    f.close();
    loaded = true;
    error = "";
    return true;
  }

  void unload() {
    free(nodes); free(ways); free(refs);
    nodes = nullptr; ways = nullptr; refs = nullptr;
    loaded = false;
  }

  double originLat() const { return hdr.originLatE7 / 1e7; }
  double originLon() const { return hdr.originLonE7 / 1e7; }

  // Nearest node that has a path home. Returns -1 if none.
  int32_t nearestRoutable(float x, float y, float* outDist = nullptr) const {
    if (!loaded) return -1;
    int32_t best = -1;
    float bestD2 = 3.4e38f;
    for (uint32_t i = 0; i < hdr.nodeCount; i++) {
      const MapNode& n = nodes[i];
      if (n.parent == -2) continue;
      float dx = n.x - x, dy = n.y - y;
      float d2 = dx * dx + dy * dy;
      if (d2 < bestD2) { bestD2 = d2; best = (int32_t)i; }
    }
    if (outDist) *outDist = best >= 0 ? sqrtf(bestD2) : 0;
    return best;
  }

  // Walk the route from `start` until `metres` have been covered.
  int32_t lookahead(int32_t start, float metres) const {
    if (!loaded || start < 0 || uint32_t(start) >= hdr.nodeCount) return -1;
    int32_t cur = start;
    float walked = 0;
    for (int guard = 0; guard < 20000; guard++) {
      int32_t p = nodes[cur].parent;
      if (p < 0) return cur;                       // reached home
      float dx = nodes[p].x - nodes[cur].x, dy = nodes[p].y - nodes[cur].y;
      walked += sqrtf(dx * dx + dy * dy);
      cur = p;
      if (walked >= metres) return cur;
    }
    return cur;
  }
};
