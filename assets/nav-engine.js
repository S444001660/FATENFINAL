// =================================================================
// UQU Indoor Navigation Engine — A* Pathfinding + Route Rendering
// =================================================================
(function () {
  'use strict';

  // ── Walking speed calibration ──
  // Building is ~120m wide. Map is 0–100%. So 1% ≈ 1.2m
  const METERS_PER_UNIT = 1.2;
  const WALK_SPEED_MPS  = 1.2; // average walking speed

  // ── NavEngine class (Thin Client) ──
  class NavEngine {
    constructor() {
      this.nodes = {};     // nodeId → { x, y, roomId?, type }
      this.adj   = {};     // nodeId → [{ to, weight, accessible }]
      this._built = false;
    }

    // Build graph locally for snapping and point-lookup utilities
    buildGraph() {
      const mapData  = window.MAP_DATA || [];
      const navGraph = window.NAV_GRAPH || { nodes: {}, edges: [] };

      mapData.forEach(room => {
        if (!room.doors) return;
        room.doors.forEach(door => {
          const nodeId = room.id + '__' + door.id;
          this.nodes[nodeId] = {
            x: door.x,
            y: door.y,
            roomId: room.id,
            type: room.type === 'stairs' ? 'stairs' : 'door'
          };
        });
      });

      Object.keys(navGraph.nodes).forEach(id => {
        this.nodes[id] = { ...navGraph.nodes[id] };
      });

      Object.keys(this.nodes).forEach(id => { this.adj[id] = []; });

      navGraph.edges.forEach(edge => {
        const a = this.nodes[edge.from];
        const b = this.nodes[edge.to];
        if (!a || !b) return;
        const weight = edge.weight != null ? edge.weight : Math.hypot(a.x - b.x, a.y - b.y);
        const accessible = edge.accessible !== false;
        this.adj[edge.from].push({ to: edge.to, weight, accessible });
        if (!edge.oneWay) {
          this.adj[edge.to].push({ to: edge.from, weight, accessible });
        }
      });

      this._built = true;
    }

    /**
     * findPath(fromRoomId, toRoomId, options)
     * Remote call to FastAPI navigation engine.
     */
    async findPath(fromRoomId, toRoomId, options = {}) {
      try {
        const baseUrl = window.AGENT_BASE_URL || 'http://localhost:8000';
        const res = await fetch(`${baseUrl}/api/nav/route`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            fromRoom: fromRoomId,
            toRoom: toRoomId,
            accessible: !!options.accessible
          })
        });

        if (!res.ok) throw new Error('فشل العثور على مسار');
        const data = await res.json();
        
        // Enhance with local smoothing
        data.smoothPoints = this._smoothPath(data.points);
        return data;
      } catch (err) {
        console.error('NavEngine Error:', err);
        return null;
      }
    }

    /**
     * findPathFromNode
     * Currently points back to findPath for simplicity, 
     * or could be expanded if backend supports nodeIds directly.
     */
    async findPathFromNode(startNodeId, toRoomId, options = {}) {
      // Find room for node
      const node = this.nodes[startNodeId];
      if (node && node.roomId) return this.findPath(node.roomId, toRoomId, options);
      
      // If it's a generic waypoint, we'd need a backend endpoint that accepts nodeIds.
      // For now, we'll return null or implement the node logic.
      return null;
    }

    // ── Smoothing: Kept local for visual fluidness ──
    _smoothPath(points) {
      if (points.length <= 2) return points.map(p => ({ x: p.x, y: p.y }));

      const result = [{ x: points[0].x, y: points[0].y }];
      const tension = 0.3;

      for (let i = 0; i < points.length - 1; i++) {
        const p0 = points[Math.max(i - 1, 0)];
        const p1 = points[i];
        const p2 = points[i + 1];
        const p3 = points[Math.min(i + 2, points.length - 1)];

        for (let t = 0.1; t <= 1.0; t += 0.1) {
          const t2 = t * t;
          const t3 = t2 * t;
          const x = 0.5 * (
            (2 * p1.x) + (-p0.x + p2.x) * t +
            (2 * p0.x - 5 * p1.x + 4 * p2.x - p3.x) * t2 +
            (-p0.x + 3 * p1.x - 3 * p2.x + p3.x) * t3
          );
          const y = 0.5 * (
            (2 * p1.y) + (-p0.y + p2.y) * t +
            (2 * p0.y - 5 * p1.y + 4 * p2.y - p3.y) * t2 +
            (-p0.y + 3 * p1.y - 3 * p2.y + p3.y) * t3
          );
          result.push({ x, y });
        }
      }
      return result;
    }

    toSvgPath(smoothPoints) {
      if (smoothPoints.length < 2) return '';
      let d = `M ${smoothPoints[0].x} ${smoothPoints[0].y}`;
      if (smoothPoints.length === 2) {
        d += ` L ${smoothPoints[1].x} ${smoothPoints[1].y}`;
        return d;
      }
      for (let i = 1; i < smoothPoints.length - 1; i++) {
        const midX = (smoothPoints[i].x + smoothPoints[i + 1].x) / 2;
        const midY = (smoothPoints[i].y + smoothPoints[i + 1].y) / 2;
        d += ` Q ${smoothPoints[i].x} ${smoothPoints[i].y} ${midX} ${midY}`;
      }
      const last = smoothPoints[smoothPoints.length - 1];
      const secondLast = smoothPoints[smoothPoints.length - 2];
      d += ` Q ${secondLast.x} ${secondLast.y} ${last.x} ${last.y}`;
      return d;
    }
  }

  // ── NavRenderer — draws route on SVG ──
  class NavRenderer {
    constructor(svgElement) {
      this.svg = svgElement;
      this.overlayGroup = null;
      this._ensureOverlay();
    }

    _ensureOverlay() {
      this.overlayGroup = this.svg.querySelector('#nav-overlay');
      if (!this.overlayGroup) {
        const ns = 'http://www.w3.org/2000/svg';
        this.overlayGroup = document.createElementNS(ns, 'g');
        this.overlayGroup.id = 'nav-overlay';
        this.svg.appendChild(this.overlayGroup);
      }
    }

    drawRoute(routeResult, navEngine) {
      this._ensureOverlay();
      this.clearRoute();

      const ns = 'http://www.w3.org/2000/svg';
      const { smoothPoints, points } = routeResult;

      if (smoothPoints.length < 2) return;

      // Defs for markers and animations
      let defs = this.svg.querySelector('defs');
      if (!defs) {
        defs = document.createElementNS(ns, 'defs');
        this.svg.insertBefore(defs, this.svg.firstChild);
      }

      // Arrow marker
      if (!defs.querySelector('#nav-arrow')) {
        const marker = document.createElementNS(ns, 'marker');
        marker.setAttribute('id', 'nav-arrow');
        marker.setAttribute('viewBox', '0 0 10 10');
        marker.setAttribute('refX', '5');
        marker.setAttribute('refY', '5');
        marker.setAttribute('markerWidth', '0.6');
        marker.setAttribute('markerHeight', '0.6');
        marker.setAttribute('orient', 'auto-start-reverse');
        const arrowPath = document.createElementNS(ns, 'path');
        arrowPath.setAttribute('d', 'M 0 0 L 10 5 L 0 10 z');
        arrowPath.setAttribute('fill', '#6366f1');
        marker.appendChild(arrowPath);
        defs.appendChild(marker);
      }

      // Route shadow (wider, semi-transparent)
      const pathD = navEngine.toSvgPath(smoothPoints);

      const shadow = document.createElementNS(ns, 'path');
      shadow.setAttribute('d', pathD);
      shadow.setAttribute('fill', 'none');
      shadow.setAttribute('stroke', 'rgba(99,102,241,0.25)');
      shadow.setAttribute('stroke-width', '1.2');
      shadow.setAttribute('stroke-linecap', 'round');
      shadow.setAttribute('stroke-linejoin', 'round');
      this.overlayGroup.appendChild(shadow);

      // Main route path
      const routePath = document.createElementNS(ns, 'path');
      routePath.setAttribute('d', pathD);
      routePath.setAttribute('fill', 'none');
      routePath.setAttribute('stroke', '#6366f1');
      routePath.setAttribute('stroke-width', '0.5');
      routePath.setAttribute('stroke-linecap', 'round');
      routePath.setAttribute('stroke-linejoin', 'round');
      routePath.setAttribute('stroke-dasharray', '1.5 0.8');
      routePath.classList.add('nav-route-path');
      this.overlayGroup.appendChild(routePath);

      // Direction arrows along path at intervals
      const step = Math.max(1, Math.floor(smoothPoints.length / 6));
      for (let i = step; i < smoothPoints.length - step; i += step) {
        const p = smoothPoints[i];
        const pNext = smoothPoints[Math.min(i + 1, smoothPoints.length - 1)];
        const angle = Math.atan2(pNext.y - p.y, pNext.x - p.x) * 180 / Math.PI;

        const arrow = document.createElementNS(ns, 'polygon');
        arrow.setAttribute('points', '-0.3,-0.2 0.3,0 -0.3,0.2');
        arrow.setAttribute('fill', '#6366f1');
        arrow.setAttribute('transform', `translate(${p.x},${p.y}) rotate(${angle})`);
        arrow.style.opacity = '0.7';
        this.overlayGroup.appendChild(arrow);
      }

      // Start marker (green pulse)
      const start = points[0];
      const startCircleOuter = document.createElementNS(ns, 'circle');
      startCircleOuter.setAttribute('cx', start.x);
      startCircleOuter.setAttribute('cy', start.y);
      startCircleOuter.setAttribute('r', '1.0');
      startCircleOuter.setAttribute('fill', 'rgba(34,197,94,0.3)');
      startCircleOuter.classList.add('nav-pulse');
      this.overlayGroup.appendChild(startCircleOuter);

      const startCircle = document.createElementNS(ns, 'circle');
      startCircle.setAttribute('cx', start.x);
      startCircle.setAttribute('cy', start.y);
      startCircle.setAttribute('r', '0.5');
      startCircle.setAttribute('fill', '#22c55e');
      startCircle.setAttribute('stroke', '#fff');
      startCircle.setAttribute('stroke-width', '0.12');
      this.overlayGroup.appendChild(startCircle);

      // End marker (red pin)
      const end = points[points.length - 1];
      const endCircleOuter = document.createElementNS(ns, 'circle');
      endCircleOuter.setAttribute('cx', end.x);
      endCircleOuter.setAttribute('cy', end.y);
      endCircleOuter.setAttribute('r', '1.0');
      endCircleOuter.setAttribute('fill', 'rgba(239,68,68,0.3)');
      endCircleOuter.classList.add('nav-pulse');
      this.overlayGroup.appendChild(endCircleOuter);

      const endCircle = document.createElementNS(ns, 'circle');
      endCircle.setAttribute('cx', end.x);
      endCircle.setAttribute('cy', end.y);
      endCircle.setAttribute('r', '0.5');
      endCircle.setAttribute('fill', '#ef4444');
      endCircle.setAttribute('stroke', '#fff');
      endCircle.setAttribute('stroke-width', '0.12');
      this.overlayGroup.appendChild(endCircle);
    }

    clearRoute() {
      if (this.overlayGroup) {
        this.overlayGroup.innerHTML = '';
      }
    }

    // Highlight a room polygon (start=green, end=red)
    highlightRoom(engine, roomId, color) {
      const entry = engine._roomGroups.get(roomId);
      if (!entry) return;
      const poly = entry.group.querySelector('polygon');
      if (poly) {
        poly.style.fill = color + '33';
        poly.style.stroke = color;
        poly.style.strokeWidth = '0.25';
      }
    }

    clearHighlight(engine, roomId) {
      const entry = engine._roomGroups.get(roomId);
      if (!entry) return;
      const poly = entry.group.querySelector('polygon');
      if (poly) {
        poly.style.fill = 'transparent';
        poly.style.stroke = 'transparent';
        poly.style.strokeWidth = '0.15';
      }
    }
  }

  window.NavEngine   = NavEngine;
  window.NavRenderer = NavRenderer;
})();
