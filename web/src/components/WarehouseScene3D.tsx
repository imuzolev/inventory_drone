import { useEffect, useRef, useState } from 'react';
import {
  AbstractMesh,
  Animation,
  ArcRotateCamera,
  Color3,
  Color4,
  CubicEase,
  DirectionalLight,
  DynamicTexture,
  EasingFunction,
  Engine,
  HemisphericLight,
  HighlightLayer,
  Matrix,
  Mesh,
  MeshBuilder,
  PBRMaterial,
  PointerEventTypes,
  Scene,
  SceneLoader,
  ShadowGenerator,
  TransformNode,
  Vector3,
} from '@babylonjs/core';
import '@babylonjs/loaders/glTF';
import { Eye, Layers, Maximize2, Minus, Plus, RotateCcw } from 'lucide-react';
import type {
  DayComparison,
  HistoryDayEntry,
  InventoryFlightResult,
  LocationResult,
  RackFilterId,
} from '../types';
import { STATUS_META, formatSignedInt } from '../utils/inventory';

export interface FocusRequest {
  index: string;
  nonce: number;
}

interface WarehouseScene3DProps {
  data: InventoryFlightResult;
  comparison: DayComparison;
  activeDay: HistoryDayEntry;
  compareDay: HistoryDayEntry | null;
  selectedSku: string | null;
  selectedLocationIndex: string | null;
  rackFilter: RackFilterId;
  tierFilter: number | null;
  onChangeRackFilter: (rack: RackFilterId) => void;
  onChangeTierFilter: (tier: number | null) => void;
  drawerOpen: boolean;
  focusRequest: FocusRequest | null;
  onSelectLocation: (index: string) => void;
  onOpenHistory?: () => void;
}

type ViewMode = '3D' | '2D';
type S2Side = 'aisle1' | 'aisle2';

interface SlotVisual {
  index: string;
  rackId: 'S1' | 'S2' | 'S3';
  tier: number;
  root: TransformNode;
  pickMesh: Mesh;
  palletNode: TransformNode | null;
  boxNode: TransformNode | null;
  boxMainMesh: Mesh | null;
  boxChildMeshes: AbstractMesh[];
  palletMeshes: AbstractMesh[];
  ghostMesh: Mesh;
  outlineMesh: Mesh;
  centerWorld: Vector3;
  calloutAnchorWorld: Vector3;
  facingDirZ: number;
}

interface HoverTooltip {
  location: LocationResult;
  x: number;
  y: number;
}

// Centered 3/4 isometric framing: all 3 racks and floor badges (С1/С2/С3) cleanly inside the compact hall
const OVERVIEW_ALPHA = -Math.PI * 0.72;
const OVERVIEW_BETA = 1.04;
const OVERVIEW_RADIUS = 18.2;
const OVERVIEW_TARGET = new Vector3(-0.60, 1.95, -0.35);

function createDarkFloorTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('darkFloorTex', { width: 512, height: 512 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#151e30';
  ctx.fillRect(0, 0, 512, 512);

  for (let i = 0; i < 4800; i += 1) {
    const x = (i * 97 + (i % 13) * 7) % 512;
    const y = (i * 193 + Math.floor(i / 4)) % 512;
    const shade = 20 + ((i * 23) % 12);
    ctx.fillStyle = `rgb(${shade}, ${shade + 7}, ${shade + 18})`;
    ctx.fillRect(x, y, 3, 2);
  }

  for (let b = 0; b < 6; b += 1) {
    ctx.fillStyle = 'rgba(148, 163, 184, 0.022)';
    ctx.fillRect(0, b * 86, 512, 34);
  }

  ctx.strokeStyle = 'rgba(5, 9, 17, 0.45)';
  ctx.lineWidth = 2;
  for (const pos of [0, 256]) {
    ctx.beginPath();
    ctx.moveTo(pos, 0);
    ctx.lineTo(pos, 512);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, pos);
    ctx.lineTo(512, pos);
    ctx.stroke();
  }
  tex.uScale = 12;
  tex.vScale = 10;
  tex.update();
  return tex;
}

function createDarkWallTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('darkWallTex', { width: 512, height: 512 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#0d1422';
  ctx.fillRect(0, 0, 512, 512);

  for (let y = 0; y < 410; y += 16) {
    ctx.fillStyle = y % 64 === 0 ? 'rgba(4, 8, 16, 0.55)' : 'rgba(148, 163, 184, 0.03)';
    ctx.fillRect(0, y, 512, y % 64 === 0 ? 2 : 3);
  }

  ctx.fillStyle = '#0a101c';
  ctx.fillRect(0, 410, 512, 102);
  ctx.fillStyle = 'rgba(148, 163, 184, 0.08)';
  ctx.fillRect(0, 410, 512, 2);

  tex.uScale = 5;
  tex.vScale = 1.1;
  tex.update();
  return tex;
}

function createKraftTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('kraftCardboardTex', { width: 256, height: 256 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#d39f68';
  ctx.fillRect(0, 0, 256, 256);
  for (let y = 0; y < 256; y += 3) {
    const v = ((y * 17) % 14) - 7;
    ctx.fillStyle = `rgba(${186 + v}, ${136 + v}, ${84 + v}, 0.22)`;
    ctx.fillRect(0, y, 256, 1.5);
  }
  ctx.strokeStyle = 'rgba(72, 46, 22, 0.28)';
  ctx.lineWidth = 6;
  ctx.strokeRect(3, 3, 250, 250);
  tex.update();
  return tex;
}

function createFloorZoneBadgeTexture(
  scene: Scene,
  label: string,
  highlighted: boolean,
): DynamicTexture {
  const tex = new DynamicTexture(
    `zoneBadge_${label}_${highlighted ? 'hi' : 'lo'}`,
    { width: 256, height: 256 },
    scene,
    true,
  );
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.clearRect(0, 0, 256, 256);

  const r = 42;
  const pad = 26;
  const size = 256 - pad * 2;
  ctx.beginPath();
  ctx.moveTo(pad + r, pad);
  ctx.lineTo(pad + size - r, pad);
  ctx.quadraticCurveTo(pad + size, pad, pad + size, pad + r);
  ctx.lineTo(pad + size, pad + size - r);
  ctx.quadraticCurveTo(pad + size, pad + size, pad + size - r, pad + size);
  ctx.lineTo(pad + r, pad + size);
  ctx.quadraticCurveTo(pad, pad + size, pad, pad + size - r);
  ctx.lineTo(pad, pad + r);
  ctx.quadraticCurveTo(pad, pad, pad + r, pad);
  ctx.closePath();

  ctx.fillStyle = highlighted ? 'rgba(37, 99, 235, 0.44)' : 'rgba(13, 21, 38, 0.80)';
  ctx.fill();
  ctx.shadowColor = highlighted ? '#38bdf8' : '#60a5fa';
  ctx.shadowBlur = highlighted ? 28 : 12;
  ctx.strokeStyle = highlighted ? '#93c5fd' : 'rgba(148, 197, 255, 0.65)';
  ctx.lineWidth = highlighted ? 12 : 7;
  ctx.stroke();

  ctx.shadowBlur = highlighted ? 18 : 6;
  ctx.fillStyle = highlighted ? '#ffffff' : '#dbeafe';
  ctx.font = '800 104px "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, 128, 134);

  tex.hasAlpha = true;
  tex.update();
  return tex;
}

function animateCamera(
  scene: Scene,
  camera: ArcRotateCamera,
  target: Vector3,
  alpha: number,
  beta: number,
  radius: number,
) {
  const fps = 60;
  const frames = 28;
  const ease = new CubicEase();
  ease.setEasingMode(EasingFunction.EASINGMODE_EASEINOUT);

  let deltaAlpha = ((alpha - camera.alpha + Math.PI) % (2 * Math.PI)) - Math.PI;
  if (deltaAlpha < -Math.PI) deltaAlpha += 2 * Math.PI;
  const targetAlpha = camera.alpha + deltaAlpha;

  const anims: Array<[string, number | Vector3, number | Vector3, number]> = [
    ['target', camera.target.clone(), target, Animation.ANIMATIONTYPE_VECTOR3],
    ['alpha', camera.alpha, targetAlpha, Animation.ANIMATIONTYPE_FLOAT],
    ['beta', camera.beta, beta, Animation.ANIMATIONTYPE_FLOAT],
    ['radius', camera.radius, radius, Animation.ANIMATIONTYPE_FLOAT],
  ];

  scene.stopAnimation(camera);
  for (const [prop, from, to, type] of anims) {
    const anim = new Animation(`cam_${prop}`, prop, fps, type, Animation.ANIMATIONLOOPMODE_CONSTANT);
    anim.setKeys([
      { frame: 0, value: from },
      { frame: frames, value: to },
    ]);
    anim.setEasingFunction(ease);
    camera.animations.push(anim);
  }
  scene.beginAnimation(camera, 0, frames, false, 1, () => {
    camera.animations = [];
  });
}

function setSubtreeVisible(node: TransformNode | null, visible: boolean) {
  if (!node) return;
  node.setEnabled(visible);
  for (const m of node.getChildMeshes()) {
    m.isVisible = visible;
  }
}

export function WarehouseScene3D({
  data,
  comparison,
  activeDay,
  compareDay,
  selectedSku,
  selectedLocationIndex,
  rackFilter,
  tierFilter,
  onChangeRackFilter,
  onChangeTierFilter,
  drawerOpen,
  focusRequest,
  onSelectLocation,
  onOpenHistory,
}: WarehouseScene3DProps) {
  const viewportRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const calloutElRef = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<Scene | null>(null);
  const cameraRef = useRef<ArcRotateCamera | null>(null);
  const hlRef = useRef<HighlightLayer | null>(null);
  const slotsMapRef = useRef<Map<string, SlotVisual>>(new Map());
  const rackStructNodesRef = useRef<Map<string, TransformNode>>(new Map());
  const badgeMatsRef = useRef<
    Map<string, { mesh: Mesh; mat: PBRMaterial; hiTex: DynamicTexture; loTex: DynamicTexture }>
  >(new Map());

  const dataRef = useRef(data);
  dataRef.current = data;
  const selectedLocIndexRef = useRef<string | null>(selectedLocationIndex);
  selectedLocIndexRef.current = selectedLocationIndex;
  const drawerOpenRef = useRef(drawerOpen);
  drawerOpenRef.current = drawerOpen;
  const onSelectLocationRef = useRef(onSelectLocation);
  onSelectLocationRef.current = onSelectLocation;

  const matsRef = useRef<{
    kraftDefault: PBRMaterial;
    kraftFocusGreen: PBRMaterial;
    kraftSkuTint: PBRMaterial;
    kraftDim: PBRMaterial;
    kraftWarn: PBRMaterial;
    kraftConflict: PBRMaterial;
    tapeDefault: PBRMaterial;
    tapeGreen: PBRMaterial;
    tapeDim: PBRMaterial;
    labelDefault: PBRMaterial;
    labelGreen: PBRMaterial;
    labelDim: PBRMaterial;
    palletDefault: PBRMaterial;
    palletDim: PBRMaterial;
    ghostMat: PBRMaterial;
    emptySubtle: PBRMaterial;
    emptySelected: PBRMaterial;
    unconfirmedMat: PBRMaterial;
  } | null>(null);

  const [viewMode, setViewMode] = useState<ViewMode>('3D');
  const [s2Side, setS2Side] = useState<S2Side>('aisle1');
  const [hoveredTooltip, setHoveredTooltip] = useState<HoverTooltip | null>(null);
  const [sceneReady, setSceneReady] = useState(false);

  // Build scene ONCE for the warehouse geometry (instant day switching without flicker!)
  const warehouseKey = `${data.warehouse.racks.length}_${data.locations.length}`;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;

    const initialData = dataRef.current;
    setSceneReady(false);

    const engine = new Engine(canvas, true, {
      preserveDrawingBuffer: true,
      stencil: true,
      antialias: true,
      powerPreference: 'high-performance',
    });
    const scene = new Scene(engine);
    scene.clearColor = new Color4(0.039, 0.060, 0.106, 1.0);
    scene.ambientColor = new Color3(0.16, 0.21, 0.30);
    scene.fogMode = Scene.FOGMODE_EXP2;
    scene.fogColor = new Color3(0.039, 0.060, 0.108);
    scene.fogDensity = 0.0045;
    sceneRef.current = scene;

    const camera = new ArcRotateCamera(
      'warehouseCam',
      OVERVIEW_ALPHA,
      OVERVIEW_BETA,
      OVERVIEW_RADIUS,
      OVERVIEW_TARGET.clone(),
      scene,
    );
    camera.attachControl(canvas, true);
    camera.lowerRadiusLimit = 2.6;
    camera.upperRadiusLimit = 26.5;
    camera.lowerBetaLimit = 0.08;
    camera.upperBetaLimit = Math.PI / 2 - 0.05;
    camera.wheelDeltaPercentage = 0.03;
    camera.panningSensibility = 420;
    camera.panningInertia = 0.72;
    camera.inertia = 0.78;
    camera.minZ = 0.15;
    camera.maxZ = 140.0;
    cameraRef.current = camera;

    // Studio dark warehouse lighting
    const hemi = new HemisphericLight('hemi', new Vector3(0.08, 1, -0.15), scene);
    hemi.intensity = 0.92;
    hemi.diffuse = new Color3(0.86, 0.92, 1.0);
    hemi.groundColor = new Color3(0.14, 0.18, 0.26);

    const sun = new DirectionalLight('sun', new Vector3(0.42, -1.0, 0.34), scene);
    sun.position = new Vector3(-14, 24, -12);
    sun.intensity = 2.05;
    sun.diffuse = new Color3(1.0, 0.95, 0.88);

    const rim = new DirectionalLight('rim', new Vector3(-0.55, -0.45, -0.55), scene);
    rim.intensity = 0.78;
    rim.diffuse = new Color3(0.54, 0.76, 1.0);

    const shadows = new ShadowGenerator(2048, sun);
    shadows.useBlurExponentialShadowMap = true;
    shadows.blurKernel = 18;
    shadows.darkness = 0.48;

    const hl = new HighlightLayer('hl', scene, {
      blurHorizontalSize: 1.0,
      blurVerticalSize: 1.0,
    });
    hl.innerGlow = false;
    hl.outerGlow = true;
    hlRef.current = hl;

    // Materials
    const kraftTex = createKraftTexture(scene);

    const kraftDefault = new PBRMaterial('kraftDefault', scene);
    kraftDefault.albedoTexture = kraftTex;
    kraftDefault.albedoColor = new Color3(0.98, 0.87, 0.72);
    kraftDefault.metallic = 0.0;
    kraftDefault.roughness = 0.78;

    // Bright neon emerald green cube (matching reference photo!)
    const kraftFocusGreen = new PBRMaterial('kraftFocusGreen', scene);
    kraftFocusGreen.albedoColor = new Color3(0.18, 0.92, 0.42);
    kraftFocusGreen.emissiveColor = new Color3(0.14, 0.68, 0.26);
    kraftFocusGreen.metallic = 0.04;
    kraftFocusGreen.roughness = 0.28;

    // Clear emerald-teal highlight for sibling boxes of the currently selected SKU
    const kraftSkuTint = new PBRMaterial('kraftSkuTint', scene);
    kraftSkuTint.albedoTexture = kraftTex;
    kraftSkuTint.albedoColor = new Color3(0.56, 0.96, 0.76);
    kraftSkuTint.emissiveColor = new Color3(0.08, 0.34, 0.22);
    kraftSkuTint.metallic = 0.04;
    kraftSkuTint.roughness = 0.46;

    const kraftDim = new PBRMaterial('kraftDim', scene);
    kraftDim.albedoColor = new Color3(0.24, 0.28, 0.34);
    kraftDim.metallic = 0.0;
    kraftDim.roughness = 0.94;

    const kraftWarn = new PBRMaterial('kraftWarn', scene);
    kraftWarn.albedoTexture = kraftTex;
    kraftWarn.albedoColor = new Color3(1.0, 0.68, 0.22);
    kraftWarn.emissiveColor = new Color3(0.28, 0.14, 0.0);
    kraftWarn.metallic = 0.04;
    kraftWarn.roughness = 0.52;

    const kraftConflict = new PBRMaterial('kraftConflict', scene);
    kraftConflict.albedoColor = new Color3(0.92, 0.24, 0.26);
    kraftConflict.emissiveColor = new Color3(0.26, 0.03, 0.04);
    kraftConflict.metallic = 0.04;
    kraftConflict.roughness = 0.52;

    const tapeDefault = new PBRMaterial('tapeDefault', scene);
    tapeDefault.albedoColor = new Color3(0.58, 0.42, 0.24);
    tapeDefault.metallic = 0.0;
    tapeDefault.roughness = 0.44;

    const tapeGreen = new PBRMaterial('tapeGreen', scene);
    tapeGreen.albedoColor = new Color3(0.32, 0.98, 0.54);
    tapeGreen.emissiveColor = new Color3(0.16, 0.66, 0.28);
    tapeGreen.metallic = 0.0;
    tapeGreen.roughness = 0.30;

    const tapeDim = new PBRMaterial('tapeDim', scene);
    tapeDim.albedoColor = new Color3(0.18, 0.21, 0.26);
    tapeDim.metallic = 0.0;
    tapeDim.roughness = 0.95;

    const labelDefault = new PBRMaterial('labelDefault', scene);
    labelDefault.albedoColor = new Color3(0.95, 0.95, 0.94);
    labelDefault.metallic = 0.0;
    labelDefault.roughness = 0.58;

    const labelGreen = new PBRMaterial('labelGreen', scene);
    labelGreen.albedoColor = new Color3(0.65, 1.0, 0.78);
    labelGreen.emissiveColor = new Color3(0.20, 0.75, 0.38);
    labelGreen.metallic = 0.0;
    labelGreen.roughness = 0.30;

    const labelDim = new PBRMaterial('labelDim', scene);
    labelDim.albedoColor = new Color3(0.28, 0.31, 0.37);
    labelDim.metallic = 0.0;
    labelDim.roughness = 0.95;

    const palletDefault = new PBRMaterial('palletDefault', scene);
    palletDefault.albedoColor = new Color3(0.60, 0.44, 0.28);
    palletDefault.metallic = 0.0;
    palletDefault.roughness = 0.86;

    const palletDim = new PBRMaterial('palletDim', scene);
    palletDim.albedoColor = new Color3(0.20, 0.23, 0.28);
    palletDim.metallic = 0.0;
    palletDim.roughness = 0.96;

    // Translucent icy-blue ghost box ("Положение на <дату сравнения>", matching reference!)
    const ghostMat = new PBRMaterial('ghostMat', scene);
    ghostMat.albedoColor = new Color3(0.46, 0.76, 1.0);
    ghostMat.emissiveColor = new Color3(0.18, 0.46, 0.86);
    ghostMat.metallic = 0.04;
    ghostMat.roughness = 0.24;
    ghostMat.alpha = 0.38;
    ghostMat.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;
    ghostMat.backFaceCulling = false;

    const emptySubtle = new PBRMaterial('emptySubtle', scene);
    emptySubtle.albedoColor = new Color3(0.18, 0.26, 0.40);
    emptySubtle.metallic = 0.0;
    emptySubtle.roughness = 0.9;
    emptySubtle.alpha = 0.05;
    emptySubtle.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    const emptySelected = new PBRMaterial('emptySelected', scene);
    emptySelected.albedoColor = new Color3(0.18, 0.88, 0.52);
    emptySelected.emissiveColor = new Color3(0.08, 0.38, 0.20);
    emptySelected.metallic = 0.0;
    emptySelected.roughness = 0.5;
    emptySelected.alpha = 0.32;
    emptySelected.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    const unconfirmedMat = new PBRMaterial('unconfirmedMat', scene);
    unconfirmedMat.albedoColor = new Color3(0.64, 0.34, 0.96);
    unconfirmedMat.emissiveColor = new Color3(0.20, 0.07, 0.38);
    unconfirmedMat.metallic = 0.0;
    unconfirmedMat.roughness = 0.75;
    unconfirmedMat.alpha = 0.30;
    unconfirmedMat.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    matsRef.current = {
      kraftDefault,
      kraftFocusGreen,
      kraftSkuTint,
      kraftDim,
      kraftWarn,
      kraftConflict,
      tapeDefault,
      tapeGreen,
      tapeDim,
      labelDefault,
      labelGreen,
      labelDim,
      palletDefault,
      palletDim,
      ghostMat,
      emptySubtle,
      emptySelected,
      unconfirmedMat,
    };

    // Industrial cobalt-blue rack uprights + amber-gold beams (matching reference!)
    const rackBlueMat = new PBRMaterial('rackBlueMat', scene);
    rackBlueMat.albedoColor = new Color3(0.12, 0.34, 0.78);
    rackBlueMat.emissiveColor = new Color3(0.02, 0.06, 0.16);
    rackBlueMat.metallic = 0.58;
    rackBlueMat.roughness = 0.36;

    const hallSteelMat = new PBRMaterial('hallSteelMat', scene);
    hallSteelMat.albedoColor = new Color3(0.09, 0.13, 0.20);
    hallSteelMat.metallic = 0.52;
    hallSteelMat.roughness = 0.48;

    const beamYellowMat = new PBRMaterial('beamYellowMat', scene);
    beamYellowMat.albedoColor = new Color3(0.95, 0.66, 0.14);
    beamYellowMat.emissiveColor = new Color3(0.09, 0.04, 0.0);
    beamYellowMat.metallic = 0.24;
    beamYellowMat.roughness = 0.36;

    const deckBarMat = new PBRMaterial('deckBarMat', scene);
    deckBarMat.albedoColor = new Color3(0.18, 0.24, 0.33);
    deckBarMat.metallic = 0.55;
    deckBarMat.roughness = 0.48;

    const ledMat = new PBRMaterial('ledMat', scene);
    ledMat.albedoColor = new Color3(1.0, 1.0, 1.0);
    ledMat.emissiveColor = new Color3(0.96, 0.98, 1.0);
    ledMat.metallic = 0.0;
    ledMat.roughness = 0.1;

    const wh = initialData.warehouse;
    const cxUe = wh.center_x_m;
    const cyUe = (wh.aisles_y_m[0] + wh.aisles_y_m[1]) / 2.0;
    const toBx = (xUe: number) => xUe - cxUe;
    const toBz = (yUe: number) => yUe - cyUe;

    // Compact warehouse bay sized proportionally for the 3 real racks С1–С3 (34m x 28m, height 11.2m)
    const HALL_W = 34;
    const HALL_D = 28;
    const HALL_H = 11.2;

    // Polished dark epoxy concrete floor
    const floor = MeshBuilder.CreateGround('floor', { width: HALL_W, height: HALL_D }, scene);
    const floorMat = new PBRMaterial('floorMat', scene);
    floorMat.albedoTexture = createDarkFloorTexture(scene);
    floorMat.albedoColor = new Color3(1.0, 1.0, 1.0);
    floorMat.metallic = 0.22;
    floorMat.roughness = 0.42;
    floor.material = floorMat;
    floor.receiveShadows = true;
    floor.isPickable = false;

    // Minimal dark architectural warehouse walls
    const wallMat = new PBRMaterial('wallMat', scene);
    wallMat.albedoTexture = createDarkWallTexture(scene);
    wallMat.metallic = 0.18;
    wallMat.roughness = 0.68;
    wallMat.backFaceCulling = true;

    const wallSpecs: Array<{ name: string; w: number; pos: Vector3; rotY: number }> = [
      { name: 'wallNorth', w: HALL_W, pos: new Vector3(0, HALL_H / 2, HALL_D / 2), rotY: 0 },
      { name: 'wallSouth', w: HALL_W, pos: new Vector3(0, HALL_H / 2, -HALL_D / 2), rotY: Math.PI },
      { name: 'wallEast', w: HALL_D, pos: new Vector3(HALL_W / 2, HALL_H / 2, 0), rotY: Math.PI / 2 },
      { name: 'wallWest', w: HALL_D, pos: new Vector3(-HALL_W / 2, HALL_H / 2, 0), rotY: -Math.PI / 2 },
    ];
    for (const ws of wallSpecs) {
      const plane = MeshBuilder.CreatePlane(ws.name, { width: ws.w, height: HALL_H }, scene);
      plane.position = ws.pos;
      plane.rotation.y = ws.rotY;
      plane.material = wallMat;
      plane.receiveShadows = true;
      plane.isPickable = false;
    }

    // Perimeter structural steel columns along the 34x28m walls
    const colProto = MeshBuilder.CreateBox(
      'hallColProto',
      { width: 0.42, height: HALL_H, depth: 0.42 },
      scene,
    );
    colProto.material = hallSteelMat;
    colProto.isPickable = false;
    colProto.setEnabled(false);

    const colCoords: Array<[number, number]> = [];
    for (const cx of [-14, -7, 0, 7, 14]) {
      colCoords.push([cx, HALL_D / 2 - 0.25], [cx, -HALL_D / 2 + 0.25]);
    }
    for (const cz of [-10, 0, 10]) {
      colCoords.push([HALL_W / 2 - 0.25, cz], [-HALL_W / 2 + 0.25, cz]);
    }
    colCoords.forEach(([cx, cz], idx) => {
      const inst = colProto.createInstance(`hallCol_${idx}`);
      inst.position = new Vector3(cx, HALL_H / 2, cz);
      inst.isPickable = false;
    });

    // Overhead roof trusses spanning the compact 34x28m bay
    for (const tx of [-12, -4, 4, 12]) {
      const truss = MeshBuilder.CreateBox(
        `roofTruss_${tx}`,
        { width: 0.28, height: 0.46, depth: HALL_D - 0.8 },
        scene,
      );
      truss.position = new Vector3(tx, HALL_H - 0.55, 0);
      truss.material = hallSteelMat;
      truss.isPickable = false;
    }

    // Slim linear LED luminaires along the far walls only (never obstructing camera lens)
    for (const lx of [-10, 0, 10]) {
      const stripN = MeshBuilder.CreateBox(
        `wallLedN_${lx}`,
        { width: 3.0, height: 0.14, depth: 0.10 },
        scene,
      );
      stripN.position = new Vector3(lx, 9.2, HALL_D / 2 - 0.14);
      stripN.material = ledMat;
      stripN.isPickable = false;
      hl.addMesh(stripN, new Color3(0.76, 0.88, 1.0));
    }
    for (const lz of [-7, 0, 7]) {
      const stripE = MeshBuilder.CreateBox(
        `wallLedE_${lz}`,
        { width: 0.10, height: 0.14, depth: 3.0 },
        scene,
      );
      stripE.position = new Vector3(HALL_W / 2 - 0.14, 9.2, lz);
      stripE.material = ledMat;
      stripE.isPickable = false;
      hl.addMesh(stripE, new Color3(0.76, 0.88, 1.0));
    }

    // Subtle floor active sector boundary frame around С1–С3 & compact hall perimeter lane
    const laneCyanMat = new PBRMaterial('laneCyanMat', scene);
    laneCyanMat.albedoColor = new Color3(0.22, 0.56, 0.90);
    laneCyanMat.emissiveColor = new Color3(0.06, 0.18, 0.36);
    laneCyanMat.metallic = 0.0;
    laneCyanMat.roughness = 0.65;

    const laneAmberMat = new PBRMaterial('laneAmberMat', scene);
    laneAmberMat.albedoColor = new Color3(0.78, 0.56, 0.16);
    laneAmberMat.emissiveColor = new Color3(0.10, 0.06, 0.01);
    laneAmberMat.metallic = 0.0;
    laneAmberMat.roughness = 0.7;

    // Active sector perimeter frame around С1–С3
    const secLines: Array<[number, number, number, number]> = [
      [13.4, 0.09, -0.6, 8.0],
      [13.4, 0.09, -0.6, -8.0],
      [0.09, 16.1, -7.3, 0],
      [0.09, 16.1, 6.1, 0],
    ];
    secLines.forEach(([w, d, fx, fz], i) => {
      const line = MeshBuilder.CreateBox(`secLine_${i}`, { width: w, height: 0.008, depth: d }, scene);
      line.position = new Vector3(fx, 0.004, fz);
      line.material = laneCyanMat;
      line.isPickable = false;
    });

    // Subtle outer safety perimeter lines inside the compact 34x28m hall
    const avenueLines: Array<[number, number, number, number]> = [
      [25.0, 0.10, 0, 11.2],
      [25.0, 0.10, 0, -11.2],
      [0.10, 22.5, -12.5, 0],
      [0.10, 22.5, 12.5, 0],
    ];
    avenueLines.forEach(([w, d, fx, fz], i) => {
      const line = MeshBuilder.CreateBox(`aveLine_${i}`, { width: w, height: 0.007, depth: d }, scene);
      line.position = new Vector3(fx, 0.0035, fz);
      line.material = laneAmberMat;
      line.isPickable = false;
    });

    // Subtle floor guide markers & glowing rounded rack zone badges (A/С1, B/С2, C/С3)
    const badgeMats = new Map<
      string,
      { mesh: Mesh; mat: PBRMaterial; hiTex: DynamicTexture; loTex: DynamicTexture }
    >();
    badgeMatsRef.current = badgeMats;

    for (const rack of wh.racks) {
      const badge = MeshBuilder.CreateGround(
        `zoneBadge_${rack.rack_id}`,
        { width: 1.26, height: 1.26 },
        scene,
      );
      badge.position = new Vector3(-3 * wh.bay_width_m - 1.25, 0.012, toBz(rack.center_y_m));
      badge.rotation.y = Math.PI / 2;

      const hiTex = createFloorZoneBadgeTexture(scene, rack.rack_label, true);
      const loTex = createFloorZoneBadgeTexture(scene, rack.rack_label, false);
      const bMat = new PBRMaterial(`zoneBadgeMat_${rack.rack_id}`, scene);
      bMat.albedoTexture = loTex;
      bMat.emissiveTexture = loTex;
      bMat.emissiveColor = new Color3(0.65, 0.84, 1.0);
      bMat.useAlphaFromAlbedoTexture = true;
      bMat.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;
      bMat.metallic = 0.0;
      bMat.roughness = 0.45;
      badge.material = bMat;
      badge.isPickable = false;
      badgeMats.set(rack.rack_id, { mesh: badge, mat: bMat, hiTex, loTex });
    }

    // Rack structure & slots
    const faceDefs: Array<{ rackId: 'S1' | 'S2' | 'S3'; row: number; sign: 1 | -1; frontY: number }> = [
      { rackId: 'S1', row: 1, sign: 1, frontY: wh.aisles_y_m[0] + wh.half_aisle_m },
      { rackId: 'S2', row: 1, sign: -1, frontY: wh.aisles_y_m[0] - wh.half_aisle_m },
      { rackId: 'S2', row: 2, sign: 1, frontY: wh.aisles_y_m[1] + wh.half_aisle_m },
      { rackId: 'S3', row: 2, sign: -1, frontY: wh.aisles_y_m[1] - wh.half_aisle_m },
    ];

    let disposed = false;
    const slotsMap = new Map<string, SlotVisual>();
    slotsMapRef.current = slotsMap;

    const rackStructNodes = new Map<string, TransformNode>();
    for (const rid of ['S1', 'S2', 'S3'] as const) {
      rackStructNodes.set(rid, new TransformNode(`rackStruct_${rid}`, scene));
    }
    rackStructNodesRef.current = rackStructNodes;

    const loadAll = async () => {
      const [uprightRes, palletRes, boxRes] = await Promise.all([
        SceneLoader.ImportMeshAsync('', '/models/', 'rack_upright.glb', scene),
        SceneLoader.ImportMeshAsync('', '/models/', 'pallet.glb', scene),
        SceneLoader.ImportMeshAsync('', '/models/', 'box.glb', scene),
      ]);
      if (disposed) return;

      const uprightProto = uprightRes.meshes[0];
      const palletProto = palletRes.meshes[0];
      const boxProto = boxRes.meshes[0];
      uprightProto.setEnabled(false);
      palletProto.setEnabled(false);
      boxProto.setEnabled(false);

      for (const [fi, face] of faceDefs.entries()) {
        const rackParent = rackStructNodes.get(face.rackId) ?? null;
        const s = face.sign;
        const centerZ = toBz(face.frontY + s * (wh.rack_depth_m / 2.0));

        for (let j = 0; j < 4; j += 1) {
          const x = (2 * j - 3) * wh.bay_width_m;
          const uClone = uprightProto.clone(`upright_${fi}_${j}`, rackParent);
          if (uClone) {
            uClone.setEnabled(true);
            uClone.position = new Vector3(x, 0, centerZ);
            for (const m of uClone.getChildMeshes()) {
              m.setEnabled(true);
              m.isPickable = false;
              const mName = m.material?.name ?? '';
              if (!mName.toLowerCase().includes('yellow') && !mName.toLowerCase().includes('guard')) {
                m.material = rackBlueMat;
              }
              shadows.addShadowCaster(m);
              m.receiveShadows = true;
            }
          }
          if (face.row === 1 && s === -1) {
            for (const tieZ of [0.35, 2.82, 5.45]) {
              const tie = MeshBuilder.CreateBox(
                `tie_${j}_${tieZ}`,
                { width: 0.06, height: 0.06, depth: 0.14 },
                scene,
              );
              tie.parent = rackParent;
              tie.position = new Vector3(x, tieZ, 0);
              tie.material = rackBlueMat;
              tie.isPickable = false;
            }
          }
        }

        for (let t = 0; t < wh.beam_heights_m.length; t += 1) {
          const beamY = wh.beam_heights_m[t];
          const topY = wh.shelf_top_heights_m[t];
          for (const bayGroup of [-2, 0, 2]) {
            const gx = bayGroup * wh.bay_width_m;
            for (const dOff of [0.044, wh.rack_depth_m - 0.044]) {
              const beam = MeshBuilder.CreateBox(
                `beam_${fi}_${t}_${bayGroup}_${dOff}`,
                { width: 2 * wh.bay_width_m - 0.084, height: 0.21, depth: 0.088 },
                scene,
              );
              beam.parent = rackParent;
              beam.position = new Vector3(gx, beamY, toBz(face.frontY + s * dOff));
              beam.material = beamYellowMat;
              beam.isPickable = false;
              beam.receiveShadows = true;
              shadows.addShadowCaster(beam);
            }
            for (let k = 0; k < 5; k += 1) {
              const bar = MeshBuilder.CreateBox(
                `deck_${fi}_${t}_${bayGroup}_${k}`,
                { width: 0.055, height: 0.045, depth: wh.rack_depth_m - 0.18 },
                scene,
              );
              bar.parent = rackParent;
              bar.position = new Vector3(gx + (k - 2) * 0.52, topY - 0.024, centerZ);
              bar.material = deckBarMat;
              bar.isPickable = false;
            }
          }
        }
      }

      // Instantiate reusable visual nodes for all 96 slots (box + pallet + ghost + outline + pick)
      const [bw, bd, bh] = wh.box_dims_m;
      for (const loc of initialData.locations) {
        const root = new TransformNode(`slot_${loc.cell_qr}`, scene);
        const bx = toBx(loc.coords_m.x);
        const boxCenterZ = toBz(loc.coords_m.box_center_y);
        const palletCenterZ = toBz(loc.coords_m.front_y + loc.coords_m.sign * 0.52);
        const facingDirZ = -loc.coords_m.sign;

        let boxMainMesh: Mesh | null = null;
        let boxChildMeshes: AbstractMesh[] = [];
        let palletMeshes: AbstractMesh[] = [];

        const pClone = palletProto.clone(`pallet_${loc.cell_qr}`, root);
        if (pClone) {
          pClone.position = new Vector3(bx, loc.coords_m.shelf_top_z, palletCenterZ);
          palletMeshes = pClone.getChildMeshes();
          for (const pm of palletMeshes) {
            pm.material = palletDefault;
            pm.isPickable = false;
            pm.receiveShadows = true;
            shadows.addShadowCaster(pm);
          }
        }

        const bClone = boxProto.clone(`box_${loc.cell_qr}`, root);
        if (bClone) {
          bClone.position = new Vector3(bx, loc.coords_m.box_bottom_z, boxCenterZ);
          bClone.rotation = new Vector3(0, facingDirZ > 0 ? 0 : Math.PI, 0);
          boxChildMeshes = bClone.getChildMeshes();
          for (const bm of boxChildMeshes) {
            bm.isPickable = false;
            bm.receiveShadows = true;
            shadows.addShadowCaster(bm);
            // Store original submesh kind once so reactive updates can switch materials cleanly
            const origName = (bm.material?.name ?? '').toLowerCase();
            bm.metadata = {
              partKind: origName.includes('tape')
                ? 'tape'
                : origName.includes('label')
                  ? 'label'
                  : 'kraft',
            };
            if (bm instanceof Mesh && origName.includes('kraft')) {
              boxMainMesh = bm;
            }
          }
          if (!boxMainMesh && boxChildMeshes[0] instanceof Mesh) {
            boxMainMesh = boxChildMeshes[0];
          }
        }

        // Translucent icy-blue ghost box for "Положение на <дату сравнения>"
        const ghostMesh = MeshBuilder.CreateBox(
          `ghost_${loc.cell_qr}`,
          { width: bw + 0.04, height: bh + 0.04, depth: bd + 0.04 },
          scene,
        );
        ghostMesh.parent = root;
        ghostMesh.position = new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ);
        ghostMesh.material = ghostMat;
        ghostMesh.enableEdgesRendering();
        ghostMesh.edgesWidth = 3.0;
        ghostMesh.edgesColor = new Color4(0.68, 0.88, 1.0, 0.96);
        ghostMesh.isPickable = false;
        ghostMesh.isVisible = false;

        // Outline mesh for empty / unconfirmed slots
        const outlineMesh = MeshBuilder.CreateBox(
          `outline_${loc.cell_qr}`,
          { width: bw, height: bh, depth: bd },
          scene,
        );
        outlineMesh.parent = root;
        outlineMesh.position = new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ);
        outlineMesh.enableEdgesRendering();
        outlineMesh.edgesWidth = 2.0;
        outlineMesh.edgesColor = new Color4(0.35, 0.45, 0.62, 0.25);
        outlineMesh.material = emptySubtle;
        outlineMesh.isPickable = false;
        outlineMesh.isVisible = false;

        const pickMesh = MeshBuilder.CreateBox(
          `pick_${loc.cell_qr}`,
          { width: bw + 0.1, height: bh + 0.16, depth: bd + 0.1 },
          scene,
        );
        pickMesh.parent = root;
        pickMesh.position = new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ);
        pickMesh.visibility = 0.0;
        pickMesh.isPickable = true;
        pickMesh.metadata = { slotIndex: loc.index };

        slotsMap.set(loc.index, {
          index: loc.index,
          rackId: loc.rack_id,
          tier: loc.tier,
          root,
          pickMesh,
          palletNode: pClone ?? null,
          boxNode: bClone ?? null,
          boxMainMesh,
          boxChildMeshes,
          palletMeshes,
          ghostMesh,
          outlineMesh,
          centerWorld: new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ),
          calloutAnchorWorld: new Vector3(bx, loc.coords_m.box_center_z + bh * 0.56, boxCenterZ),
          facingDirZ,
        });
      }

      setSceneReady(true);
    };

    void loadAll();

    // Update 3D-projected floating callout smoothly every render frame
    scene.onBeforeRenderObservable.add(() => {
      const el = calloutElRef.current;
      if (!el) return;
      const selIdx = selectedLocIndexRef.current;
      if (!selIdx) {
        el.style.opacity = '0';
        return;
      }
      const vis = slotsMap.get(selIdx);
      if (!vis || !vis.root.isEnabled()) {
        el.style.opacity = '0';
        return;
      }
      const rw = engine.getRenderWidth();
      const rh = engine.getRenderHeight();
      const proj = Vector3.Project(
        vis.calloutAnchorWorld,
        Matrix.Identity(),
        scene.getTransformMatrix(),
        camera.viewport.toGlobal(rw, rh),
      );
      if (proj.z < 0 || proj.z > 1) {
        el.style.opacity = '0';
        return;
      }
      const dpr = engine.getHardwareScalingLevel();
      const px = proj.x * dpr;
      const py = proj.y * dpr;
      const rightPad = drawerOpenRef.current ? 372 : 120;
      const clampedX = Math.max(120, Math.min(Math.max(120, canvas.clientWidth - rightPad), px));
      const clampedY = Math.max(125, Math.min(Math.max(125, canvas.clientHeight - 48), py));
      el.style.transform = `translate3d(${clampedX.toFixed(1)}px, ${clampedY.toFixed(1)}px, 0)`;
      el.style.opacity = '1';
    });

    // Pointer hover & click
    let pointerDownPos: { x: number; y: number } | null = null;
    scene.onPointerObservable.add((info) => {
      if (info.type === PointerEventTypes.POINTERDOWN) {
        pointerDownPos = { x: scene.pointerX, y: scene.pointerY };
        return;
      }
      if (info.type === PointerEventTypes.POINTERMOVE) {
        const pick = scene.pick(scene.pointerX, scene.pointerY, (m) => Boolean(m.metadata?.slotIndex));
        const idx = (pick?.pickedMesh?.metadata?.slotIndex as string | undefined) ?? null;
        canvas.style.cursor = idx ? 'pointer' : 'grab';
        if (idx) {
          const loc = dataRef.current.locations.find((l) => l.index === idx);
          if (loc) {
            setHoveredTooltip({
              location: loc,
              x: scene.pointerX,
              y: scene.pointerY,
            });
          }
        } else {
          setHoveredTooltip(null);
        }
        return;
      }
      if (info.type === PointerEventTypes.POINTERUP && pointerDownPos) {
        const dx = scene.pointerX - pointerDownPos.x;
        const dy = scene.pointerY - pointerDownPos.y;
        pointerDownPos = null;
        if (Math.hypot(dx, dy) > 6) return;
        const pick = scene.pick(scene.pointerX, scene.pointerY, (m) => Boolean(m.metadata?.slotIndex));
        const idx = pick?.pickedMesh?.metadata?.slotIndex as string | undefined;
        if (idx) {
          onSelectLocationRef.current(idx);
        }
      }
    });

    engine.runRenderLoop(() => {
      scene.render();
    });
    const onResize = () => engine.resize();
    window.addEventListener('resize', onResize);

    const resizeObserver =
      typeof ResizeObserver !== 'undefined' && viewportRef.current
        ? new ResizeObserver(() => engine.resize())
        : null;
    if (resizeObserver && viewportRef.current) {
      resizeObserver.observe(viewportRef.current);
    }

    return () => {
      disposed = true;
      window.removeEventListener('resize', onResize);
      resizeObserver?.disconnect();
      hl.dispose();
      scene.dispose();
      engine.dispose();
      sceneRef.current = null;
      cameraRef.current = null;
      hlRef.current = null;
      matsRef.current = null;
    };
  }, [warehouseKey]);

  // Reactive update of all 96 slots on day switch, comparison toggle, selection, or filter
  useEffect(() => {
    const mats = matsRef.current;
    const hl = hlRef.current;
    if (!sceneReady || !mats || !hl) return;

    // Preserve LED strip glows while clearing slot glows
    const scene = sceneRef.current;
    hl.removeAllMeshes();
    if (scene) {
      for (const m of scene.meshes) {
        if (m instanceof Mesh && m.name.startsWith('wallLed')) {
          hl.addMesh(m, new Color3(0.76, 0.88, 1.0));
        }
      }
    }

    for (const [rid, node] of rackStructNodesRef.current.entries()) {
      setSubtreeVisible(node, rackFilter === 'ALL' || rackFilter === rid);
    }

    const locByIdx = new Map(data.locations.map((l) => [l.index, l]));
    const selectedLocObj = selectedLocationIndex ? locByIdx.get(selectedLocationIndex) ?? null : null;
    const activeRackId = selectedLocObj?.rack_id ?? 'S2';

    // Update glowing floor zone badges (respect rack isolation + highlight active rack)
    for (const [rid, info] of badgeMatsRef.current.entries()) {
      info.mesh.isVisible = rackFilter === 'ALL' || rackFilter === rid;
      const isHi = rackFilter === rid || (rackFilter === 'ALL' && rid === activeRackId);
      info.mat.albedoTexture = isHi ? info.hiTex : info.loTex;
      info.mat.emissiveTexture = isHi ? info.hiTex : info.loTex;
      info.mat.emissiveColor = isHi ? new Color3(0.78, 0.92, 1.0) : new Color3(0.42, 0.60, 0.82);
    }

    const hoveredIdx = hoveredTooltip?.location.index ?? null;
    const selectedItem = selectedSku
      ? data.catalog.find((c) => c.sku === selectedSku) ?? null
      : null;
    const hasPositiveSkuSelection = Boolean(selectedItem && selectedItem.confirmed_boxes > 0);

    for (const vis of slotsMapRef.current.values()) {
      const loc = locByIdx.get(vis.index);
      if (!loc) continue;

      const matchesRack = rackFilter === 'ALL' || loc.rack_id === rackFilter;
      const matchesTier = tierFilter === null || loc.tier === tierFilter;
      vis.root.setEnabled(matchesRack);
      vis.pickMesh.isPickable = matchesRack && matchesTier;
      if (!matchesRack) continue;

      const hasPhysicalBox =
        loc.status === 'sku_confirmed' ||
        loc.status === 'box_unidentified' ||
        loc.status === 'sku_conflict';
      const isGhost = comparison.enabled && comparison.ghostSlotIndices.has(loc.index);
      const isSelectedLoc = selectedLocationIndex === loc.index;
      const isHovered = hoveredIdx === loc.index;
      const isSkuMatch =
        hasPositiveSkuSelection &&
        loc.status === 'sku_confirmed' &&
        loc.sku === selectedSku;
      const isSiblingSku = !isSelectedLoc && isSkuMatch;
      const isDimmed =
        !matchesTier || (hasPositiveSkuSelection && !isSkuMatch && !isSelectedLoc);

      setSubtreeVisible(vis.palletNode, hasPhysicalBox);
      setSubtreeVisible(vis.boxNode, hasPhysicalBox);

      // Physical boxes
      if (hasPhysicalBox) {
        for (const bm of vis.boxChildMeshes) {
          const part = (bm.metadata?.partKind as string | undefined) ?? 'kraft';
          if (part === 'tape') {
            bm.material = isSelectedLoc
              ? mats.tapeGreen
              : isDimmed
                ? mats.tapeDim
                : mats.tapeDefault;
          } else if (part === 'label') {
            bm.material = isSelectedLoc
              ? mats.labelGreen
              : isDimmed
                ? mats.labelDim
                : mats.labelDefault;
          } else if (isSelectedLoc) {
            bm.material =
              loc.status === 'box_unidentified'
                ? mats.kraftWarn
                : loc.status === 'sku_conflict'
                  ? mats.kraftConflict
                  : mats.kraftFocusGreen;
          } else if (isDimmed) {
            bm.material = mats.kraftDim;
          } else if (loc.status === 'box_unidentified') {
            bm.material = mats.kraftWarn;
          } else if (loc.status === 'sku_conflict') {
            bm.material = mats.kraftConflict;
          } else if (isSiblingSku) {
            bm.material = mats.kraftSkuTint;
          } else {
            bm.material = mats.kraftDefault;
          }
        }
        for (const pm of vis.palletMeshes) {
          pm.material = isDimmed ? mats.palletDim : mats.palletDefault;
        }
        if (vis.boxMainMesh) {
          if (isSelectedLoc) {
            const col =
              loc.status === 'box_unidentified'
                ? new Color3(1.0, 0.64, 0.14)
                : new Color3(0.24, 1.0, 0.48);
            hl.addMesh(vis.boxMainMesh, col);
          } else if (isSiblingSku) {
            hl.addMesh(vis.boxMainMesh, new Color3(0.18, 0.78, 0.56));
          } else if (isHovered) {
            hl.addMesh(vis.boxMainMesh, new Color3(0.38, 0.78, 1.0));
          } else if (!isDimmed && loc.status === 'box_unidentified') {
            hl.addMesh(vis.boxMainMesh, new Color3(0.98, 0.60, 0.10));
          }
        }
      }

      // Translucent blue ghost box ("Положение на <дату сравнения>")
      const ghostMatchesSku =
        !hasPositiveSkuSelection || comparison.ghostSlotInfo[loc.index]?.sku === selectedSku;
      vis.ghostMesh.isVisible = isGhost && !hasPhysicalBox && matchesTier && ghostMatchesSku;
      if (vis.ghostMesh.isVisible) {
        vis.ghostMesh.edgesColor = isSelectedLoc
          ? new Color4(0.30, 0.96, 0.56, 1.0)
          : new Color4(0.68, 0.88, 1.0, 0.96);
        vis.ghostMesh.edgesWidth = isSelectedLoc || isHovered ? 3.8 : 2.9;
        hl.addMesh(vis.ghostMesh, new Color3(0.32, 0.66, 1.0));
      }

      // Subtle outline only for unconfirmed (occluded) or hovered/selected empty non-ghost slots
      const showOutline =
        !hasPhysicalBox &&
        !vis.ghostMesh.isVisible &&
        matchesTier &&
        (loc.status === 'unconfirmed' || isSelectedLoc || isHovered);
      vis.outlineMesh.isVisible = showOutline;
      if (showOutline) {
        const isUnconf = loc.status === 'unconfirmed';
        vis.outlineMesh.material = isUnconf
          ? mats.unconfirmedMat
          : isSelectedLoc
            ? mats.emptySelected
            : mats.emptySubtle;
        vis.outlineMesh.edgesWidth = isSelectedLoc ? 3.4 : 2.4;
        vis.outlineMesh.edgesColor = isUnconf
          ? new Color4(0.72, 0.40, 1.0, 0.95)
          : new Color4(0.24, 0.92, 0.54, 0.95);
      }
    }
  }, [
    sceneReady,
    data,
    comparison,
    selectedSku,
    selectedLocationIndex,
    rackFilter,
    tierFilter,
    hoveredTooltip?.location.index,
  ]);

  // Smooth camera focus inside the 3.5m aisle (never clipping into the opposite rack)
  useEffect(() => {
    if (!focusRequest || !sceneReady || !sceneRef.current || !cameraRef.current) return;
    const vis = slotsMapRef.current.get(focusRequest.index);
    if (!vis) return;
    if (rackFilter !== 'ALL' && rackFilter !== vis.rackId) {
      onChangeRackFilter('ALL');
    }
    if (tierFilter !== null && tierFilter !== vis.tier) {
      onChangeTierFilter(null);
    }
    setViewMode('3D');
    const alpha = vis.facingDirZ > 0 ? Math.PI / 2 - 0.34 : -Math.PI / 2 + 0.34;
    animateCamera(sceneRef.current, cameraRef.current, vis.centerWorld.clone(), alpha, 1.42, 3.05);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [focusRequest, sceneReady]);

  const focusRackCamera = (
    rack: RackFilterId,
    side: S2Side = s2Side,
    tier: number | null = tierFilter,
  ) => {
    if (!sceneRef.current || !cameraRef.current) return;
    setViewMode('3D');
    if (rack === 'ALL') {
      const targetY =
        tier !== null ? data.warehouse.tier_heights_m[tier - 1] ?? OVERVIEW_TARGET.y : OVERVIEW_TARGET.y;
      animateCamera(
        sceneRef.current,
        cameraRef.current,
        new Vector3(OVERVIEW_TARGET.x, targetY, OVERVIEW_TARGET.z),
        OVERVIEW_ALPHA,
        OVERVIEW_BETA,
        OVERVIEW_RADIUS,
      );
      return;
    }

    const r = data.warehouse.racks.find((x) => x.rack_id === rack);
    if (!r) return;
    const cyUe = (data.warehouse.aisles_y_m[0] + data.warehouse.aisles_y_m[1]) / 2.0;
    const zRack = r.center_y_m - cyUe;
    const targetY = tier !== null ? data.warehouse.tier_heights_m[tier - 1] ?? 2.85 : 2.85;
    const radius = tier !== null ? 9.4 : 10.6;
    const beta = tier !== null ? 1.44 : 1.38;

    let alpha = -Math.PI / 2 - 0.14;
    let zTarget = zRack;
    if (rack === 'S1') {
      alpha = -Math.PI / 2 - 0.14;
    } else if (rack === 'S3') {
      alpha = Math.PI / 2 + 0.14;
    } else if (rack === 'S2') {
      if (side === 'aisle1') {
        alpha = Math.PI / 2 + 0.14;
        zTarget = zRack + 0.35;
      } else {
        alpha = -Math.PI / 2 - 0.14;
        zTarget = zRack - 0.35;
      }
    }

    animateCamera(
      sceneRef.current,
      cameraRef.current,
      new Vector3(0, targetY, zTarget),
      alpha,
      beta,
      radius,
    );
  };

  const handleRackPreset = (rack: RackFilterId) => {
    onChangeRackFilter(rack);
    focusRackCamera(rack, s2Side, tierFilter);
  };

  const handleS2SideChange = (side: S2Side) => {
    setS2Side(side);
    focusRackCamera('S2', side, tierFilter);
  };

  const handleTierPreset = (tier: number | null) => {
    onChangeTierFilter(tier);
    if (rackFilter !== 'ALL') {
      focusRackCamera(rackFilter, s2Side, tier);
      return;
    }
    if (!sceneRef.current || !cameraRef.current) return;
    setViewMode('3D');
    if (tier === null) {
      animateCamera(
        sceneRef.current,
        cameraRef.current,
        OVERVIEW_TARGET.clone(),
        OVERVIEW_ALPHA,
        OVERVIEW_BETA,
        OVERVIEW_RADIUS,
      );
      return;
    }
    const tierY = data.warehouse.tier_heights_m[tier - 1] ?? 2.35;
    const cam = cameraRef.current;
    animateCamera(
      sceneRef.current,
      cam,
      new Vector3(cam.target.x, tierY, cam.target.z),
      cam.alpha,
      Math.min(cam.beta, 1.26),
      Math.min(cam.radius, 15.8),
    );
  };

  const handleResetView = () => {
    onChangeRackFilter('ALL');
    onChangeTierFilter(null);
    setViewMode('3D');
    if (sceneRef.current && cameraRef.current) {
      animateCamera(
        sceneRef.current,
        cameraRef.current,
        OVERVIEW_TARGET.clone(),
        OVERVIEW_ALPHA,
        OVERVIEW_BETA,
        OVERVIEW_RADIUS,
      );
    }
  };

  const handleViewMode = (mode: ViewMode) => {
    setViewMode(mode);
    if (!sceneRef.current || !cameraRef.current) return;
    if (mode === '2D') {
      animateCamera(
        sceneRef.current,
        cameraRef.current,
        new Vector3(-0.35, 1.2, 0.0),
        -Math.PI / 2,
        0.09,
        17.5,
      );
    } else {
      handleResetView();
    }
  };

  const handleZoomStep = (delta: number) => {
    if (!sceneRef.current || !cameraRef.current) return;
    const cam = cameraRef.current;
    const nextR = Math.max(3.0, Math.min(26.0, cam.radius + delta));
    animateCamera(sceneRef.current, cam, cam.target.clone(), cam.alpha, cam.beta, nextR);
  };

  const selectedLocation = selectedLocationIndex
    ? data.locations.find((l) => l.index === selectedLocationIndex) ?? null
    : null;
  const selectedCatalogItem =
    selectedLocation?.sku
      ? data.catalog.find((c) => c.sku === selectedLocation.sku) ?? null
      : null;
  const selectedSkuDelta =
    comparison.enabled && selectedCatalogItem
      ? comparison.skuDeltas[selectedCatalogItem.sku] ?? 0
      : 0;
  const selectedGhost =
    selectedLocation && comparison.enabled
      ? comparison.ghostSlotInfo[selectedLocation.index] ?? null
      : null;

  const hoverGhost =
    hoveredTooltip && comparison.enabled
      ? comparison.ghostSlotInfo[hoveredTooltip.location.index] ?? null
      : null;

  return (
    <div ref={viewportRef} className="viewport-wrap">
      <canvas
        ref={canvasRef}
        className="babylon-canvas"
        aria-label="Интерактивная 3D-сцена склада"
        onPointerLeave={() => setHoveredTooltip(null)}
      />

      {/* Compact Floating 3D Rack & Tier Filter Toolbar (as in previous version) */}
      <div className="scene-toolbar" role="toolbar" aria-label="Выбор стеллажа и яруса">
        <div className="toolbar-group">
          <span className="toolbar-label">
            <Eye size={12} /> Стеллаж
          </span>
          {(['ALL', 'S1', 'S2', 'S3'] as const).map((id) => (
            <button
              key={id}
              type="button"
              className={`seg-btn ${rackFilter === id ? 'active' : ''}`}
              onClick={() => handleRackPreset(id)}
            >
              {id === 'ALL' ? 'Все' : id === 'S1' ? 'С1' : id === 'S2' ? 'С2' : 'С3'}
            </button>
          ))}
        </div>

        {rackFilter === 'S2' && (
          <>
            <div className="toolbar-divider" />
            <div className="toolbar-group" aria-label="Сторона двустороннего стеллажа С2">
              <button
                type="button"
                className={`seg-btn seg-sub ${s2Side === 'aisle1' ? 'active' : ''}`}
                onClick={() => handleS2SideChange('aisle1')}
                title="Показать сторону С2 со стороны Прохода 1 (позиции 01–06)"
              >
                Пр. 1 (01–06)
              </button>
              <button
                type="button"
                className={`seg-btn seg-sub ${s2Side === 'aisle2' ? 'active' : ''}`}
                onClick={() => handleS2SideChange('aisle2')}
                title="Показать сторону С2 со стороны Прохода 2 (позиции 07–12)"
              >
                Пр. 2 (07–12)
              </button>
            </div>
          </>
        )}

        <div className="toolbar-divider" />

        <div className="toolbar-group">
          <span className="toolbar-label">
            <Layers size={12} /> Ярус
          </span>
          <button
            type="button"
            className={`seg-btn ${tierFilter === null ? 'active' : ''}`}
            onClick={() => handleTierPreset(null)}
          >
            Все
          </button>
          {[1, 2, 3, 4].map((t) => (
            <button
              key={t}
              type="button"
              className={`seg-btn ${tierFilter === t ? 'active' : ''}`}
              onClick={() => handleTierPreset(t)}
            >
              Я{t}
            </button>
          ))}
        </div>

        <div className="toolbar-divider" />

        <button
          type="button"
          className="reset-view-btn"
          onClick={handleResetView}
          title="Вернуться к общему виду всех трёх стеллажей"
        >
          <RotateCcw size={12} />
          Общий вид
        </button>
      </div>

      {/* Compact 3D-Projected Floating Callout with Green Stem */}
      <div
        ref={calloutElRef}
        className="scene-callout"
        style={{ opacity: 0 }}
        aria-hidden={!selectedLocation}
      >
        {selectedLocation && (
          <>
            <div
              className={`callout-card ${onOpenHistory ? 'clickable' : ''}`}
              onClick={onOpenHistory}
              title={onOpenHistory ? 'Открыть кадр дрона и историю перемещений' : undefined}
            >
              <div className="callout-top">
                <div className="callout-box-icon" aria-hidden="true">
                  <svg width="24" height="24" viewBox="0 0 42 42" fill="none">
                    <path d="M21 5L36 13.2V28.8L21 37L6 28.8V13.2L21 5Z" fill="#c79563" />
                    <path d="M21 5L36 13.2L21 21.4L6 13.2L21 5Z" fill="#e2b483" />
                    <path d="M21 21.4L36 13.2V28.8L21 37V21.4Z" fill="#a67547" />
                    <path d="M13.5 9.1L28.5 17.3" stroke="#7c522d" strokeWidth="2.4" />
                  </svg>
                </div>
                <div className="callout-meta">
                  <div className="callout-title mono">
                    {selectedLocation.sku ?? selectedLocation.index}
                  </div>
                  <div className="callout-line">
                    Зона {selectedLocation.rack_ue_name} · Стеллаж {selectedLocation.rack_label}
                  </div>
                  <div className="callout-line">
                    Ярус {selectedLocation.tier} · Ячейка{' '}
                    <span className="mono">{selectedLocation.index}</span>
                  </div>
                </div>
              </div>

              <div className="callout-bottom">
                {selectedCatalogItem ? (
                  <>
                    <strong className="callout-qty mono">
                      {selectedCatalogItem.confirmed_boxes} шт.
                    </strong>
                    {comparison.enabled && compareDay && (
                      <span
                        className={`callout-delta ${
                          selectedSkuDelta > 0
                            ? 'pos'
                            : selectedSkuDelta < 0
                              ? 'neg'
                              : 'neutral'
                        }`}
                      >
                        {selectedSkuDelta !== 0
                          ? `${formatSignedInt(selectedSkuDelta)} шт. (к ${compareDay.shortLabel})`
                          : `без изм. (к ${compareDay.shortLabel})`}
                      </span>
                    )}
                  </>
                ) : selectedGhost && compareDay ? (
                  <>
                    <strong className="callout-qty">Пусто</strong>
                    <span className="callout-delta neg">
                      Было: {selectedGhost.sku} ({compareDay.shortLabel})
                    </span>
                  </>
                ) : (
                  <span className="callout-delta warn">{selectedLocation.status_label}</span>
                )}
              </div>
            </div>
            <div className="callout-stem" />
            <div className="callout-anchor-dot" />
          </>
        )}
      </div>

      {/* Right-Edge Vertical Camera Rail: 3D | 2D | + | - | [ ] */}
      <div
        className={`viewport-rail ${drawerOpen ? 'shifted' : ''}`}
        aria-label="Управление 3D-камерой"
      >
        <button
          type="button"
          className={`rail-btn ${viewMode === '3D' ? 'active-green' : ''}`}
          onClick={() => handleViewMode('3D')}
          title="Изометрический 3D-вид"
        >
          3D
        </button>
        <button
          type="button"
          className={`rail-btn ${viewMode === '2D' ? 'active-green' : ''}`}
          onClick={() => handleViewMode('2D')}
          title="План сверху (2D)"
        >
          2D
        </button>
        <button
          type="button"
          className="rail-btn"
          onClick={() => handleZoomStep(-2.4)}
          aria-label="Приблизить"
          title="Приблизить"
        >
          <Plus size={14} />
        </button>
        <button
          type="button"
          className="rail-btn"
          onClick={() => handleZoomStep(2.4)}
          aria-label="Отдалить"
          title="Отдалить"
        >
          <Minus size={14} />
        </button>
        <button
          type="button"
          className="rail-btn"
          onClick={handleResetView}
          aria-label="Сбросить вид"
          title="Сбросить вид"
        >
          <Maximize2 size={13} />
        </button>
      </div>

      {/* Compact Bottom-Right Legend (1-to-1 with reference photo!) */}
      <div
        className={`scene-legend ${drawerOpen ? 'shifted' : ''}`}
        aria-label="Условные обозначения"
      >
        <div className="legend-row">
          <span className="legend-swatch sw-current" />
          <span>Текущее положение ({activeDay.shortLabel})</span>
        </div>
        {comparison.enabled && compareDay && (
          <div className="legend-row">
            <span className="legend-swatch sw-ghost" />
            <span>Положение на {compareDay.shortLabel}</span>
          </div>
        )}
      </div>

      {/* Hover Tooltip */}
      {hoveredTooltip && (
        <div
          className="scene-tooltip"
          style={{
            left: Math.min(hoveredTooltip.x + 18, window.innerWidth - 300),
            top: Math.max(14, hoveredTooltip.y - 16),
          }}
        >
          <div className="tooltip-top">
            <strong className="mono">{hoveredTooltip.location.index}</strong>
            <span
              className={`mini-status-pill tone-${
                STATUS_META[hoveredTooltip.location.status].tone
              }`}
            >
              {STATUS_META[hoveredTooltip.location.status].shortLabel}
            </span>
          </div>
          {hoveredTooltip.location.sku && hoveredTooltip.location.product_name ? (
            <div className="tooltip-product">
              <span className="mono">{hoveredTooltip.location.sku}</span> ·{' '}
              {hoveredTooltip.location.product_name}
            </div>
          ) : hoverGhost && compareDay ? (
            <div className="tooltip-ghost">
              На {compareDay.shortLabel}: <span className="mono">{hoverGhost.sku}</span> (
              {hoverGhost.productName})
              {hoverGhost.movedTo ? ` → ${hoverGhost.movedTo}` : ' (выбыл)'}
            </div>
          ) : (
            <div className="tooltip-status">{hoveredTooltip.location.status_label}</div>
          )}
        </div>
      )}

      {!sceneReady && (
        <div className="scene-loading">Загрузка 3D-моделей склада (glTF 2.0 / WebGL 2)…</div>
      )}
    </div>
  );
}
