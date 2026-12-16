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
import { Eye, Layers, RotateCcw } from 'lucide-react';
import type { InventoryFlightResult, LocationResult } from '../types';
import { STATUS_META } from '../utils/inventory';

export interface FocusRequest {
  index: string;
  nonce: number;
}

interface WarehouseScene3DProps {
  data: InventoryFlightResult;
  selectedSku: string | null;
  selectedLocationIndex: string | null;
  focusRequest: FocusRequest | null;
  onSelectLocation: (index: string) => void;
}

type RackFilterId = 'ALL' | 'S1' | 'S2' | 'S3';
type S2Side = 'aisle1' | 'aisle2';

interface SlotVisual {
  location: LocationResult;
  root: TransformNode;
  pickMesh: Mesh;
  boxMainMesh: Mesh | null;
  boxChildMeshes: AbstractMesh[];
  palletMeshes: AbstractMesh[];
  outlineMesh: Mesh | null;
  centerWorld: Vector3;
  facingDirZ: number; // +1 means front faces +Z in Babylon, -1 means front faces -Z
}

interface HoverTooltip {
  location: LocationResult;
  x: number;
  y: number;
}

const OVERVIEW_ALPHA = -Math.PI * 0.74;
const OVERVIEW_BETA = 1.15;
const OVERVIEW_RADIUS = 18.8;
const OVERVIEW_TARGET = new Vector3(0.0, 2.55, -0.15);

function createConcreteTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('concreteTex', { width: 512, height: 512 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#a7afb9';
  ctx.fillRect(0, 0, 512, 512);

  // Subtle troweled warehouse floor variation
  for (let i = 0; i < 6500; i += 1) {
    const x = (i * 97 + (i % 13) * 7) % 512;
    const y = (i * 193 + Math.floor(i / 4)) % 512;
    const shade = 152 + ((i * 29) % 28);
    ctx.fillStyle = `rgb(${shade}, ${shade + 4}, ${shade + 9})`;
    ctx.fillRect(x, y, 3, 2);
  }

  // Subtle polished concrete sheen bands
  for (let b = 0; b < 6; b += 1) {
    ctx.fillStyle = 'rgba(255, 255, 255, 0.03)';
    ctx.fillRect(0, b * 86, 512, 34);
  }

  // Crisp saw-cut concrete expansion joints
  ctx.strokeStyle = 'rgba(55, 65, 81, 0.34)';
  ctx.lineWidth = 2.5;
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
  tex.uScale = 14;
  tex.vScale = 12;
  tex.update();
  return tex;
}

function createWallCladdingTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('wallCladdingTex', { width: 512, height: 512 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;

  // Upper insulated industrial sandwich panels (light cool steel grey)
  ctx.fillStyle = '#c8d0da';
  ctx.fillRect(0, 0, 512, 512);

  // Horizontal panel seams & subtle trapezoidal ribs
  for (let y = 0; y < 385; y += 14) {
    ctx.fillStyle = y % 56 === 0 ? 'rgba(51, 65, 85, 0.24)' : 'rgba(71, 85, 105, 0.07)';
    ctx.fillRect(0, y, 512, y % 56 === 0 ? 2 : 4);
  }

  // Clerestory daylight ribbon windows near roofline (y: 42..98)
  ctx.fillStyle = '#334155';
  ctx.fillRect(0, 38, 512, 64);
  ctx.fillStyle = '#eef4fb';
  for (let wx = 12; wx < 512; wx += 84) {
    ctx.fillRect(wx, 44, 72, 52);
    ctx.fillStyle = 'rgba(203, 213, 225, 0.45)';
    ctx.fillRect(wx, 44, 72, 10);
    ctx.fillStyle = '#eef4fb';
  }

  // Lower reinforced concrete dado wall (bottom ~2.5m -> y: 385..512)
  ctx.fillStyle = '#8b94a0';
  ctx.fillRect(0, 385, 512, 127);
  ctx.fillStyle = 'rgba(30, 41, 59, 0.28)';
  ctx.fillRect(0, 385, 512, 4);

  // Industrial safety bumper stripe along dado wall
  ctx.fillStyle = '#d49a1a';
  ctx.fillRect(0, 424, 512, 10);
  ctx.fillStyle = '#1e293b';
  ctx.fillRect(0, 434, 512, 4);

  tex.uScale = 5;
  tex.vScale = 1;
  tex.update();
  return tex;
}

function createDockDoorTexture(scene: Scene, dockLabel: string): DynamicTexture {
  const tex = new DynamicTexture(`dock_${dockLabel}`, { width: 256, height: 320 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;

  // Dark steel dock frame
  ctx.fillStyle = '#1e293b';
  ctx.fillRect(0, 0, 256, 320);

  // Header sign bar
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(12, 10, 232, 46);
  ctx.fillStyle = '#e5a91f';
  ctx.fillRect(12, 52, 232, 4);
  ctx.fillStyle = '#f8fafc';
  ctx.font = '700 24px "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(dockLabel, 128, 33);

  // Sectional metallic roller shutter slats
  ctx.fillStyle = '#9aa4b2';
  ctx.fillRect(18, 64, 220, 248);
  for (let y = 64; y < 312; y += 26) {
    ctx.fillStyle = 'rgba(30, 41, 59, 0.36)';
    ctx.fillRect(18, y, 220, 3);
    ctx.fillStyle = 'rgba(255, 255, 255, 0.14)';
    ctx.fillRect(18, y + 3, 220, 4);
  }
  // Small industrial vision windows on door
  ctx.fillStyle = '#253244';
  for (const wx of [44, 104, 164]) {
    ctx.fillRect(wx, 120, 48, 20);
    ctx.fillStyle = '#cbd5e1';
    ctx.fillRect(wx + 3, 123, 42, 14);
    ctx.fillStyle = '#253244';
  }
  // Safety chevron bottom strip
  ctx.fillStyle = '#d99b18';
  ctx.fillRect(18, 294, 220, 18);
  ctx.fillStyle = '#1e293b';
  for (let sx = 18; sx < 238; sx += 28) {
    ctx.beginPath();
    ctx.moveTo(sx, 312);
    ctx.lineTo(sx + 12, 294);
    ctx.lineTo(sx + 22, 294);
    ctx.lineTo(sx + 10, 312);
    ctx.closePath();
    ctx.fill();
  }

  tex.update();
  return tex;
}

function createFloorStencilTexture(scene: Scene, text: string): DynamicTexture {
  const tex = new DynamicTexture(`stencil_${text}`, { width: 512, height: 128 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.clearRect(0, 0, 512, 128);
  ctx.fillStyle = 'rgba(229, 173, 36, 0.84)';
  ctx.font = '800 58px "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 256, 66);
  tex.hasAlpha = true;
  tex.update();
  return tex;
}

function createSectorBannerTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('sectorBannerTex', { width: 1024, height: 192 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(0, 0, 1024, 192);
  ctx.fillStyle = '#e5a91f';
  ctx.fillRect(0, 0, 18, 192);
  ctx.fillRect(0, 178, 1024, 14);
  ctx.fillStyle = '#f8fafc';
  ctx.font = '700 62px "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillText('СЕКТОР A  ·  СТЕЛЛАЖИ С1–С3', 52, 82);
  ctx.fillStyle = '#94a3b8';
  ctx.font = '600 32px "Segoe UI", system-ui, sans-serif';
  ctx.fillText('ЗОНА АВТОНОМНОЙ ИНВЕНТАРИЗАЦИИ БПЛА  ·  96 МЕСТ ХРАНЕНИЯ', 52, 140);
  tex.update();
  return tex;
}

function createKraftTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('kraftTex', { width: 256, height: 256 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#bc9060';
  ctx.fillRect(0, 0, 256, 256);
  for (let y = 0; y < 256; y += 3) {
    const v = ((y * 17) % 14) - 7;
    ctx.fillStyle = `rgba(${156 + v}, ${116 + v}, ${76 + v}, 0.24)`;
    ctx.fillRect(0, y, 256, 1.5);
  }
  ctx.strokeStyle = 'rgba(74, 52, 28, 0.28)';
  ctx.lineWidth = 6;
  ctx.strokeRect(3, 3, 250, 250);
  tex.update();
  return tex;
}

function createRackSignTexture(scene: Scene, label: string, sub: string): DynamicTexture {
  const tex = new DynamicTexture(`sign_${label}`, { width: 256, height: 256 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(0, 0, 256, 256);
  ctx.strokeStyle = '#e5a91f';
  ctx.lineWidth = 14;
  ctx.strokeRect(10, 10, 236, 236);
  ctx.fillStyle = '#ffffff';
  ctx.font = '700 112px "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, 128, 114);
  ctx.fillStyle = '#e5a91f';
  ctx.font = '600 34px "Segoe UI", system-ui, sans-serif';
  ctx.fillText(sub, 128, 196);
  tex.update();
  return tex;
}

function createArucoPadTexture(scene: Scene): DynamicTexture {
  const tex = new DynamicTexture('arucoPadTex', { width: 256, height: 256 }, scene, true);
  const ctx = tex.getContext() as CanvasRenderingContext2D;
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, 256, 256);
  ctx.strokeStyle = '#e5a91f';
  ctx.lineWidth = 14;
  ctx.strokeRect(7, 7, 242, 242);
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(44, 44, 168, 168);
  ctx.fillStyle = '#f8fafc';
  const pattern = [
    [0, 1, 0, 1],
    [1, 0, 1, 1],
    [0, 1, 1, 0],
    [1, 1, 0, 1],
  ];
  for (let r = 0; r < 4; r += 1) {
    for (let c = 0; c < 4; c += 1) {
      if (pattern[r][c]) {
        ctx.fillRect(68 + c * 30, 68 + r * 30, 30, 30);
      }
    }
  }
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

function setNodeSubtreeVisible(node: TransformNode, visible: boolean) {
  node.setEnabled(visible);
  for (const m of node.getChildMeshes()) {
    m.isVisible = visible;
  }
}

export function WarehouseScene3D({
  data,
  selectedSku,
  selectedLocationIndex,
  focusRequest,
  onSelectLocation,
}: WarehouseScene3DProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const sceneRef = useRef<Scene | null>(null);
  const cameraRef = useRef<ArcRotateCamera | null>(null);
  const hlRef = useRef<HighlightLayer | null>(null);
  const slotsMapRef = useRef<Map<string, SlotVisual>>(new Map());
  const rackStructNodesRef = useRef<Map<string, TransformNode>>(new Map());
  const matsRef = useRef<{
    kraftDefault: PBRMaterial;
    kraftHighlight: PBRMaterial;
    kraftDim: PBRMaterial;
    kraftWarn: PBRMaterial;
    kraftConflict: PBRMaterial;
    tapeDefault: PBRMaterial;
    tapeDim: PBRMaterial;
    labelDefault: PBRMaterial;
    labelHighlight: PBRMaterial;
    labelDim: PBRMaterial;
    palletDefault: PBRMaterial;
    palletDim: PBRMaterial;
    emptyDefault: PBRMaterial;
    emptyActive: PBRMaterial;
    unconfirmedMat: PBRMaterial;
  } | null>(null);
  const hoveredIndexRef = useRef<string | null>(null);
  const onSelectLocationRef = useRef(onSelectLocation);
  onSelectLocationRef.current = onSelectLocation;

  const [rackFilter, setRackFilter] = useState<RackFilterId>('ALL');
  const [s2Side, setS2Side] = useState<S2Side>('aisle1');
  const [tierFilter, setTierFilter] = useState<number | null>(null);
  const [hoveredTooltip, setHoveredTooltip] = useState<HoverTooltip | null>(null);
  const [sceneReady, setSceneReady] = useState(false);

  // Build Babylon.js 9 scene & load .glb assets whenever flight data changes
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;

    setSceneReady(false);
    setRackFilter('ALL');
    setTierFilter(null);
    setS2Side('aisle1');

    const engine = new Engine(canvas, true, {
      preserveDrawingBuffer: true,
      stencil: true,
      antialias: true,
      powerPreference: 'high-performance',
    });
    const scene = new Scene(engine);
    scene.clearColor = new Color4(0.82, 0.85, 0.89, 1.0);
    scene.ambientColor = new Color3(0.28, 0.31, 0.36);
    scene.fogMode = Scene.FOGMODE_EXP2;
    scene.fogColor = new Color3(0.83, 0.86, 0.90);
    scene.fogDensity = 0.0042;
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
    camera.lowerRadiusLimit = 2.0;
    camera.upperRadiusLimit = 28.0;
    camera.lowerBetaLimit = 0.16;
    camera.upperBetaLimit = Math.PI / 2 - 0.03;
    camera.wheelDeltaPercentage = 0.03;
    camera.panningSensibility = 620;
    camera.panningInertia = 0.72;
    camera.inertia = 0.78;
    camera.minZ = 0.1;
    cameraRef.current = camera;

    // Industrial warehouse high-bay + daylight clerestory lighting
    const hemi = new HemisphericLight('hemi', new Vector3(0.08, 1, -0.15), scene);
    hemi.intensity = 0.82;
    hemi.diffuse = new Color3(0.95, 0.97, 1.0);
    hemi.groundColor = new Color3(0.42, 0.46, 0.52);

    const sun = new DirectionalLight('sun', new Vector3(0.42, -1.0, 0.34), scene);
    sun.position = new Vector3(-14, 24, -12);
    sun.intensity = 1.62;
    sun.diffuse = new Color3(1.0, 0.98, 0.94);

    const rim = new DirectionalLight('rim', new Vector3(-0.55, -0.5, -0.5), scene);
    rim.intensity = 0.48;
    rim.diffuse = new Color3(0.84, 0.91, 1.0);

    const shadows = new ShadowGenerator(2048, sun);
    shadows.useBlurExponentialShadowMap = true;
    shadows.blurKernel = 18;
    shadows.darkness = 0.38;

    const hl = new HighlightLayer('hl', scene, {
      blurHorizontalSize: 0.75,
      blurVerticalSize: 0.75,
    });
    hl.innerGlow = false;
    hl.outerGlow = true;
    hlRef.current = hl;

    // Shared PBR materials
    const kraftTex = createKraftTexture(scene);

    const kraftDefault = new PBRMaterial('kraftDefault', scene);
    kraftDefault.albedoTexture = kraftTex;
    kraftDefault.albedoColor = new Color3(0.92, 0.84, 0.74);
    kraftDefault.metallic = 0.0;
    kraftDefault.roughness = 0.86;

    const kraftHighlight = new PBRMaterial('kraftHighlight', scene);
    kraftHighlight.albedoColor = new Color3(0.16, 0.48, 0.98);
    kraftHighlight.emissiveColor = new Color3(0.10, 0.26, 0.62);
    kraftHighlight.metallic = 0.06;
    kraftHighlight.roughness = 0.34;

    const kraftDim = new PBRMaterial('kraftDim', scene);
    kraftDim.albedoColor = new Color3(0.48, 0.50, 0.53);
    kraftDim.metallic = 0.0;
    kraftDim.roughness = 0.95;

    const kraftWarn = new PBRMaterial('kraftWarn', scene);
    kraftWarn.albedoTexture = kraftTex;
    kraftWarn.albedoColor = new Color3(0.96, 0.70, 0.28);
    kraftWarn.emissiveColor = new Color3(0.20, 0.11, 0.0);
    kraftWarn.metallic = 0.04;
    kraftWarn.roughness = 0.68;

    const kraftConflict = new PBRMaterial('kraftConflict', scene);
    kraftConflict.albedoColor = new Color3(0.86, 0.22, 0.22);
    kraftConflict.emissiveColor = new Color3(0.18, 0.02, 0.02);
    kraftConflict.metallic = 0.04;
    kraftConflict.roughness = 0.62;

    const tapeDefault = new PBRMaterial('tapeDefault', scene);
    tapeDefault.albedoColor = new Color3(0.54, 0.40, 0.25);
    tapeDefault.metallic = 0.0;
    tapeDefault.roughness = 0.46;

    const tapeDim = new PBRMaterial('tapeDim', scene);
    tapeDim.albedoColor = new Color3(0.40, 0.42, 0.44);
    tapeDim.metallic = 0.0;
    tapeDim.roughness = 0.95;

    const labelDefault = new PBRMaterial('labelDefault', scene);
    labelDefault.albedoColor = new Color3(0.95, 0.95, 0.94);
    labelDefault.metallic = 0.0;
    labelDefault.roughness = 0.62;

    const labelHighlight = new PBRMaterial('labelHighlight', scene);
    labelHighlight.albedoColor = new Color3(0.97, 0.99, 1.0);
    labelHighlight.emissiveColor = new Color3(0.24, 0.36, 0.58);
    labelHighlight.metallic = 0.0;
    labelHighlight.roughness = 0.38;

    const labelDim = new PBRMaterial('labelDim', scene);
    labelDim.albedoColor = new Color3(0.60, 0.62, 0.65);
    labelDim.metallic = 0.0;
    labelDim.roughness = 0.95;

    const palletDefault = new PBRMaterial('palletDefault', scene);
    palletDefault.albedoColor = new Color3(0.64, 0.49, 0.32);
    palletDefault.metallic = 0.0;
    palletDefault.roughness = 0.88;

    const palletDim = new PBRMaterial('palletDim', scene);
    palletDim.albedoColor = new Color3(0.46, 0.48, 0.50);
    palletDim.metallic = 0.0;
    palletDim.roughness = 0.96;

    const emptyDefault = new PBRMaterial('emptyDefault', scene);
    emptyDefault.albedoColor = new Color3(0.06, 0.64, 0.45);
    emptyDefault.metallic = 0.0;
    emptyDefault.roughness = 0.9;
    emptyDefault.alpha = 0.08;
    emptyDefault.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    const emptyActive = new PBRMaterial('emptyActive', scene);
    emptyActive.albedoColor = new Color3(0.08, 0.70, 0.50);
    emptyActive.emissiveColor = new Color3(0.02, 0.18, 0.12);
    emptyActive.metallic = 0.0;
    emptyActive.roughness = 0.8;
    emptyActive.alpha = 0.26;
    emptyActive.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    const unconfirmedMat = new PBRMaterial('unconfirmedMat', scene);
    unconfirmedMat.albedoColor = new Color3(0.54, 0.24, 0.86);
    unconfirmedMat.emissiveColor = new Color3(0.12, 0.04, 0.22);
    unconfirmedMat.metallic = 0.0;
    unconfirmedMat.roughness = 0.85;
    unconfirmedMat.alpha = 0.24;
    unconfirmedMat.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;

    matsRef.current = {
      kraftDefault,
      kraftHighlight,
      kraftDim,
      kraftWarn,
      kraftConflict,
      tapeDefault,
      tapeDim,
      labelDefault,
      labelHighlight,
      labelDim,
      palletDefault,
      palletDim,
      emptyDefault,
      emptyActive,
      unconfirmedMat,
    };

    const steelMat = new PBRMaterial('steelMat', scene);
    steelMat.albedoColor = new Color3(0.15, 0.19, 0.25);
    steelMat.metallic = 0.68;
    steelMat.roughness = 0.42;

    const hallSteelMat = new PBRMaterial('hallSteelMat', scene);
    hallSteelMat.albedoColor = new Color3(0.24, 0.29, 0.36);
    hallSteelMat.metallic = 0.55;
    hallSteelMat.roughness = 0.48;

    const beamYellowMat = new PBRMaterial('beamYellowMat', scene);
    beamYellowMat.albedoColor = new Color3(0.88, 0.62, 0.10);
    beamYellowMat.metallic = 0.28;
    beamYellowMat.roughness = 0.40;

    const deckBarMat = new PBRMaterial('deckBarMat', scene);
    deckBarMat.albedoColor = new Color3(0.30, 0.34, 0.40);
    deckBarMat.metallic = 0.58;
    deckBarMat.roughness = 0.50;

    const lineYellowMat = new PBRMaterial('lineYellowMat', scene);
    lineYellowMat.albedoColor = new Color3(0.88, 0.66, 0.14);
    lineYellowMat.metallic = 0.0;
    lineYellowMat.roughness = 0.78;

    const ledMat = new PBRMaterial('ledMat', scene);
    ledMat.albedoColor = new Color3(0.98, 0.99, 1.0);
    ledMat.emissiveColor = new Color3(0.92, 0.95, 1.0);
    ledMat.metallic = 0.0;
    ledMat.roughness = 0.2;

    // Warehouse coordinate transform (UE metres -> centered Babylon Y-up metres)
    const wh = data.warehouse;
    const cxUe = wh.center_x_m;
    const cyUe = (wh.aisles_y_m[0] + wh.aisles_y_m[1]) / 2.0;
    const toBx = (xUe: number) => xUe - cxUe;
    const toBz = (yUe: number) => yUe - cyUe;

    // =========================================================================
    // LARGE COMMERCIAL WAREHOUSE HALL (44m x 38m x 14.5m Class-A clear height)
    // Perimeter walls face INWARD with backFaceCulling=true so orbit camera is
    // NEVER blocked even when zoomed far out!
    // =========================================================================
    const HALL_W = 44;
    const HALL_D = 38;
    const HALL_H = 14.5;

    // Polished industrial concrete floor
    const floor = MeshBuilder.CreateGround('floor', { width: HALL_W, height: HALL_D }, scene);
    const floorMat = new PBRMaterial('floorMat', scene);
    floorMat.albedoTexture = createConcreteTexture(scene);
    floorMat.albedoColor = new Color3(0.96, 0.97, 0.98);
    floorMat.metallic = 0.06;
    floorMat.roughness = 0.68;
    floor.material = floorMat;
    floor.receiveShadows = true;
    floor.isPickable = false;

    // Inward-facing industrial walls
    const wallMat = new PBRMaterial('wallMat', scene);
    wallMat.albedoTexture = createWallCladdingTexture(scene);
    wallMat.metallic = 0.14;
    wallMat.roughness = 0.72;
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

    // Perimeter structural steel columns aligned cleanly BETWEEN dock doors & sector banner
    for (const cz of [-14.5, -4.6, 4.6, 14.5]) {
      const colE = MeshBuilder.CreateBox(
        `hallColE_${cz}`,
        { width: 0.36, height: HALL_H, depth: 0.36 },
        scene,
      );
      colE.position = new Vector3(HALL_W / 2 - 0.18, HALL_H / 2, cz);
      colE.material = hallSteelMat;
      colE.isPickable = false;
    }
    for (const cx of [-16, -7.5, 7.5, 16]) {
      const colN = MeshBuilder.CreateBox(
        `hallColN_${cx}`,
        { width: 0.36, height: HALL_H, depth: 0.36 },
        scene,
      );
      colN.position = new Vector3(cx, HALL_H / 2, HALL_D / 2 - 0.18);
      colN.material = hallSteelMat;
      colN.isPickable = false;
    }

    // 3 Loading dock doors (ДОК 01 / 02 / 03) on far +X wall with safety bollards
    const dockZs = [-9.2, 0, 9.2];
    dockZs.forEach((dz, idx) => {
      const dockMat = new PBRMaterial(`dockMat_${idx}`, scene);
      dockMat.albedoTexture = createDockDoorTexture(scene, `ДОК 0${idx + 1}`);
      dockMat.metallic = 0.25;
      dockMat.roughness = 0.56;
      dockMat.backFaceCulling = true;

      const door = MeshBuilder.CreatePlane(
        `dockDoor_${idx}`,
        { width: 3.6, height: 4.4 },
        scene,
      );
      door.position = new Vector3(HALL_W / 2 - 0.06, 2.2, dz);
      door.rotation.y = Math.PI / 2;
      door.material = dockMat;
      door.isPickable = false;

      // Yellow steel safety bollards flanking each dock door
      for (const bOff of [-2.05, 2.05]) {
        const bollard = MeshBuilder.CreateCylinder(
          `bollard_${idx}_${bOff}`,
          { height: 1.05, diameter: 0.16, tessellation: 12 },
          scene,
        );
        bollard.position = new Vector3(HALL_W / 2 - 0.45, 0.525, dz + bOff);
        bollard.material = beamYellowMat;
        bollard.isPickable = false;
      }
    });

    // Sector signage banner on far +Z wall above racks
    const bannerMat = new PBRMaterial('sectorBannerMat', scene);
    bannerMat.albedoTexture = createSectorBannerTexture(scene);
    bannerMat.metallic = 0.05;
    bannerMat.roughness = 0.48;
    bannerMat.backFaceCulling = true;
    const banner = MeshBuilder.CreatePlane(
      'sectorBanner',
      { width: 9.2, height: 1.7 },
      scene,
    );
    banner.position = new Vector3(0, 7.2, HALL_D / 2 - 0.08);
    banner.material = bannerMat;
    banner.isPickable = false;

    // Overhead steel roof trusses & linear high-bay LED fixtures (high at y=10.2m)
    for (const tx of [-14, -7, 0, 7, 14]) {
      const truss = MeshBuilder.CreateBox(
        `truss_${tx}`,
        { width: 0.22, height: 0.34, depth: HALL_D - 0.8 },
        scene,
      );
      truss.position = new Vector3(tx, HALL_H - 0.35, 0);
      truss.material = hallSteelMat;
      truss.isPickable = false;

      // Linear LED high-bay luminaires aligned above the aisles
      for (const lz of [-9.5, -2.85, 2.85, 9.5]) {
        const lamp = MeshBuilder.CreateBox(
          `led_${tx}_${lz}`,
          { width: 1.5, height: 0.08, depth: 0.26 },
          scene,
        );
        lamp.position = new Vector3(tx, HALL_H - 0.62, lz);
        lamp.material = ledMat;
        lamp.isPickable = false;
      }
    }

    // ArUco home pad & painted drone staging perimeter box
    const padX = toBx(wh.home_pad_xy_m[0]);
    const padZ = toBz(wh.home_pad_xy_m[1]);
    const pad = MeshBuilder.CreateBox('arucoPad', { width: 0.84, height: 0.018, depth: 0.84 }, scene);
    pad.position = new Vector3(padX, 0.009, padZ);
    const padMat = new PBRMaterial('padMat', scene);
    padMat.albedoTexture = createArucoPadTexture(scene);
    padMat.metallic = 0.0;
    padMat.roughness = 0.62;
    pad.material = padMat;
    pad.receiveShadows = true;
    pad.isPickable = false;

    // Safety perimeter frame around ArUco drone zone
    const padFrameDims: Array<[number, number, number, number]> = [
      [1.8, 0.07, padX, padZ - 0.9],
      [1.8, 0.07, padX, padZ + 0.9],
      [0.07, 1.8, padX - 0.9, padZ],
      [0.07, 1.8, padX + 0.9, padZ],
    ];
    padFrameDims.forEach(([w, d, fx, fz], i) => {
      const bar = MeshBuilder.CreateBox(`padFrame_${i}`, { width: w, height: 0.006, depth: d }, scene);
      bar.position = new Vector3(fx, 0.003, fz);
      bar.material = lineYellowMat;
      bar.isPickable = false;
    });

    // Safety aisle floor lines + aisle entrance floor stencils
    const faceDefs: Array<{ rackId: 'S1' | 'S2' | 'S3'; row: number; sign: 1 | -1; frontY: number }> = [
      { rackId: 'S1', row: 1, sign: 1, frontY: wh.aisles_y_m[0] + wh.half_aisle_m },
      { rackId: 'S2', row: 1, sign: -1, frontY: wh.aisles_y_m[0] - wh.half_aisle_m },
      { rackId: 'S2', row: 2, sign: 1, frontY: wh.aisles_y_m[1] + wh.half_aisle_m },
      { rackId: 'S3', row: 2, sign: -1, frontY: wh.aisles_y_m[1] - wh.half_aisle_m },
    ];

    for (const [fi, f] of faceDefs.entries()) {
      const stripe = MeshBuilder.CreateBox(
        `floorStripe_${fi}`,
        { width: 6 * wh.bay_width_m + 0.4, height: 0.005, depth: 0.08 },
        scene,
      );
      stripe.position = new Vector3(0, 0.003, toBz(f.frontY - f.sign * 0.24));
      stripe.material = lineYellowMat;
      stripe.receiveShadows = true;
      stripe.isPickable = false;
    }

    // Stenciled aisle numbers on floor (ПРОХОД 1 / ПРОХОД 2)
    wh.aisles_y_m.forEach((ay, idx) => {
      const stencil = MeshBuilder.CreateGround(
        `aisleStencil_${idx}`,
        { width: 2.2, height: 0.55 },
        scene,
      );
      stencil.position = new Vector3(-3 * wh.bay_width_m - 1.35, 0.006, toBz(ay));
      stencil.rotation.y = Math.PI / 2;
      const stMat = new PBRMaterial(`stencilMat_${idx}`, scene);
      const stTex = createFloorStencilTexture(scene, `ПРОХОД ${idx + 1}`);
      stMat.albedoTexture = stTex;
      stMat.useAlphaFromAlbedoTexture = true;
      stMat.transparencyMode = PBRMaterial.PBRMATERIAL_ALPHABLEND;
      stMat.metallic = 0.0;
      stMat.roughness = 0.85;
      stencil.material = stMat;
      stencil.isPickable = false;
    });

    // Load glTF 2.0 (.glb) assets and construct all 3 racks (grouped by rackId) + 96 slots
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

      // Build steel racks grouped under rackStructNodes so isolating С1/С2/С3 hides other racks cleanly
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
              shadows.addShadowCaster(m);
              m.receiveShadows = true;
            }
          }
          // Back-to-back tie struts across central gap on Rack С2
          if (face.row === 1 && s === -1) {
            for (const tieZ of [0.35, 2.82, 5.45]) {
              const tie = MeshBuilder.CreateBox(
                `tie_${j}_${tieZ}`,
                { width: 0.06, height: 0.06, depth: 0.14 },
                scene,
              );
              tie.parent = rackParent;
              tie.position = new Vector3(x, tieZ, 0);
              tie.material = steelMat;
              tie.isPickable = false;
            }
          }
        }

        // Yellow load beams & crossbars for all 4 tiers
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

      // Rack identification signboards (С1 / С2 / С3) parented to their rack
      for (const rack of wh.racks) {
        const rackParent = rackStructNodes.get(rack.rack_id) ?? null;
        const signX = -3 * wh.bay_width_m - 0.10;
        const signZ = toBz(rack.center_y_m);
        const board = MeshBuilder.CreateBox(
          `signBoard_${rack.rack_id}`,
          { width: 0.04, height: 0.56, depth: 0.56 },
          scene,
        );
        board.parent = rackParent;
        board.position = new Vector3(signX, 5.45, signZ);
        const sMat = new PBRMaterial(`signMat_${rack.rack_id}`, scene);
        sMat.albedoTexture = createRackSignTexture(
          scene,
          rack.rack_label,
          rack.double_sided ? '24+24' : '24 мест',
        );
        sMat.metallic = 0.08;
        sMat.roughness = 0.45;
        board.material = sMat;
        board.isPickable = false;
      }

      // Instantiate all 96 interactive slots
      const [bw, bd, bh] = wh.box_dims_m;
      for (const loc of data.locations) {
        const root = new TransformNode(`slot_${loc.cell_qr}`, scene);
        const bx = toBx(loc.coords_m.x);
        const boxCenterZ = toBz(loc.coords_m.box_center_y);
        const palletCenterZ = toBz(loc.coords_m.front_y + loc.coords_m.sign * 0.52);
        const facingDirZ = -loc.coords_m.sign;
        const hasPhysicalBox =
          loc.status === 'sku_confirmed' ||
          loc.status === 'box_unidentified' ||
          loc.status === 'sku_conflict';

        let boxMainMesh: Mesh | null = null;
        let boxChildMeshes: AbstractMesh[] = [];
        let palletMeshes: AbstractMesh[] = [];
        let outlineMesh: Mesh | null = null;

        if (hasPhysicalBox) {
          const pClone = palletProto.clone(`pallet_${loc.cell_qr}`, root);
          if (pClone) {
            pClone.setEnabled(true);
            pClone.position = new Vector3(bx, loc.coords_m.shelf_top_z, palletCenterZ);
            palletMeshes = pClone.getChildMeshes();
            for (const pm of palletMeshes) {
              pm.setEnabled(true);
              pm.material = palletDefault;
              pm.isPickable = false;
              pm.receiveShadows = true;
              shadows.addShadowCaster(pm);
            }
          }

          const bClone = boxProto.clone(`box_${loc.cell_qr}`, root);
          if (bClone) {
            bClone.setEnabled(true);
            bClone.position = new Vector3(bx, loc.coords_m.box_bottom_z, boxCenterZ);
            bClone.rotation = new Vector3(0, facingDirZ > 0 ? 0 : Math.PI, 0);
            boxChildMeshes = bClone.getChildMeshes();
            for (const bm of boxChildMeshes) {
              bm.setEnabled(true);
              bm.isPickable = false;
              bm.receiveShadows = true;
              shadows.addShadowCaster(bm);
              if (bm.material?.name === 'KraftCardboard' || !boxMainMesh) {
                if (bm instanceof Mesh && bm.material?.name === 'KraftCardboard') {
                  boxMainMesh = bm;
                }
              }
            }
          }
        } else {
          outlineMesh = MeshBuilder.CreateBox(
            `outline_${loc.cell_qr}`,
            { width: bw, height: bh, depth: bd },
            scene,
          );
          outlineMesh.parent = root;
          outlineMesh.position = new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ);
          outlineMesh.enableEdgesRendering();
          outlineMesh.edgesWidth = loc.status === 'unconfirmed' ? 2.6 : 1.7;
          outlineMesh.edgesColor =
            loc.status === 'unconfirmed'
              ? new Color4(0.56, 0.25, 0.88, 0.88)
              : new Color4(0.06, 0.64, 0.45, 0.62);
          outlineMesh.material =
            loc.status === 'unconfirmed' ? unconfirmedMat : emptyDefault;
          outlineMesh.isPickable = false;
        }

        const pickMesh = MeshBuilder.CreateBox(
          `pick_${loc.cell_qr}`,
          { width: bw + 0.08, height: bh + 0.14, depth: bd + 0.08 },
          scene,
        );
        pickMesh.parent = root;
        pickMesh.position = new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ);
        pickMesh.visibility = 0.0;
        pickMesh.isPickable = true;
        pickMesh.metadata = { slotIndex: loc.index };

        slotsMap.set(loc.index, {
          location: loc,
          root,
          pickMesh,
          boxMainMesh,
          boxChildMeshes,
          palletMeshes,
          outlineMesh,
          centerWorld: new Vector3(bx, loc.coords_m.box_center_z, boxCenterZ),
          facingDirZ,
        });
      }

      setSceneReady(true);
    };

    void loadAll();

    // Pointer hover & click handling (distinguish click from orbit drag)
    let pointerDownPos: { x: number; y: number } | null = null;
    scene.onPointerObservable.add((info) => {
      if (info.type === PointerEventTypes.POINTERDOWN) {
        pointerDownPos = { x: scene.pointerX, y: scene.pointerY };
        return;
      }
      if (info.type === PointerEventTypes.POINTERMOVE) {
        const pick = scene.pick(scene.pointerX, scene.pointerY, (m) => Boolean(m.metadata?.slotIndex));
        const idx = (pick?.pickedMesh?.metadata?.slotIndex as string | undefined) ?? null;
        hoveredIndexRef.current = idx;
        canvas.style.cursor = idx ? 'pointer' : 'grab';
        if (idx) {
          const vis = slotsMap.get(idx);
          if (vis) {
            setHoveredTooltip({
              location: vis.location,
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

    return () => {
      disposed = true;
      window.removeEventListener('resize', onResize);
      hl.dispose();
      scene.dispose();
      engine.dispose();
      sceneRef.current = null;
      cameraRef.current = null;
      hlRef.current = null;
      matsRef.current = null;
    };
  }, [data]);

  // Apply rack isolation, reactive materials, SKU highlight, solid-dimming, hover, and tier filter
  useEffect(() => {
    const mats = matsRef.current;
    const hl = hlRef.current;
    if (!sceneReady || !mats || !hl) return;

    // 1. Isolate selected rack structure (hide other racks so view is 100% unobstructed)
    for (const [rid, node] of rackStructNodesRef.current.entries()) {
      const rackVisible = rackFilter === 'ALL' || rackFilter === rid;
      setNodeSubtreeVisible(node, rackVisible);
    }

    // 2. Update all 96 slots
    hl.removeAllMeshes();
    const hoveredIdx = hoveredTooltip?.location.index ?? null;
    const selectedItem = selectedSku
      ? data.catalog.find((c) => c.sku === selectedSku) ?? null
      : null;
    const hasPositiveSkuSelection = Boolean(selectedItem && selectedItem.confirmed_boxes > 0);
    const selectedLocObj = selectedLocationIndex
      ? data.locations.find((l) => l.index === selectedLocationIndex) ?? null
      : null;
    const hasBoxLocSelection = Boolean(
      selectedLocObj &&
        (selectedLocObj.status === 'sku_confirmed' ||
          selectedLocObj.status === 'box_unidentified' ||
          selectedLocObj.status === 'sku_conflict'),
    );
    const hasAnyBoxSelection = hasPositiveSkuSelection || hasBoxLocSelection;

    for (const vis of slotsMapRef.current.values()) {
      const loc = vis.location;
      const matchesRack = rackFilter === 'ALL' || loc.rack_id === rackFilter;
      const matchesTier = tierFilter === null || loc.tier === tierFilter;
      const isSkuMatch =
        hasPositiveSkuSelection &&
        loc.status === 'sku_confirmed' &&
        loc.sku === selectedSku;
      const isSelectedLoc = selectedLocationIndex === loc.index;
      const isHighlightedBox = isSkuMatch || (isSelectedLoc && hasBoxLocSelection);
      const isHovered = hoveredIdx === loc.index;

      // Hide slots on non-selected racks cleanly when a specific rack С1/С2/С3 is isolated
      setNodeSubtreeVisible(vis.root, matchesRack);
      vis.pickMesh.isPickable = matchesRack && matchesTier;
      if (!matchesRack) continue;

      // On visible rack(s): non-selected / non-matching-tier boxes stay solid and muted (never disappearing)
      const isDimmed = !matchesTier || (hasAnyBoxSelection && !isHighlightedBox);

      if (vis.boxChildMeshes.length > 0) {
        for (const bm of vis.boxChildMeshes) {
          const origName = bm.material?.name ?? '';
          const isTape = origName.includes('Tape') || origName.includes('tape');
          const isLabel = origName.includes('Label') || origName.includes('label');

          if (isTape) {
            bm.material = isDimmed ? mats.tapeDim : mats.tapeDefault;
          } else if (isLabel) {
            bm.material = isDimmed
              ? mats.labelDim
              : isHighlightedBox
                ? mats.labelHighlight
                : mats.labelDefault;
          } else if (isHighlightedBox) {
            bm.material = mats.kraftHighlight;
          } else if (isDimmed) {
            bm.material = mats.kraftDim;
          } else if (loc.status === 'box_unidentified') {
            bm.material = mats.kraftWarn;
          } else if (loc.status === 'sku_conflict') {
            bm.material = mats.kraftConflict;
          } else {
            bm.material = mats.kraftDefault;
          }
        }
        for (const pm of vis.palletMeshes) {
          pm.material = isDimmed ? mats.palletDim : mats.palletDefault;
        }
        if (vis.boxMainMesh) {
          if (isSelectedLoc) {
            hl.addMesh(vis.boxMainMesh, new Color3(0.18, 0.56, 1.0));
          } else if (isHovered) {
            hl.addMesh(vis.boxMainMesh, new Color3(0.28, 0.64, 1.0));
          } else if (isSkuMatch) {
            hl.addMesh(vis.boxMainMesh, new Color3(0.22, 0.54, 1.0));
          } else if (!isDimmed && loc.status === 'box_unidentified') {
            hl.addMesh(vis.boxMainMesh, new Color3(0.94, 0.58, 0.08));
          } else if (!isDimmed && loc.status === 'sku_conflict') {
            hl.addMesh(vis.boxMainMesh, new Color3(0.92, 0.18, 0.18));
          }
        }
      } else if (vis.outlineMesh) {
        const isUnconfirmed = loc.status === 'unconfirmed';
        vis.outlineMesh.isVisible = matchesTier;
        if (isSelectedLoc || isHovered) {
          vis.outlineMesh.material = isUnconfirmed ? mats.unconfirmedMat : mats.emptyActive;
          vis.outlineMesh.edgesWidth = 3.6;
          vis.outlineMesh.edgesColor = isSelectedLoc
            ? new Color4(0.14, 0.44, 0.96, 1.0)
            : isUnconfirmed
              ? new Color4(0.62, 0.25, 0.95, 1.0)
              : new Color4(0.05, 0.70, 0.50, 0.95);
        } else {
          vis.outlineMesh.material = isUnconfirmed ? mats.unconfirmedMat : mats.emptyDefault;
          vis.outlineMesh.edgesWidth = isUnconfirmed ? 2.4 : 1.5;
          vis.outlineMesh.edgesColor = isDimmed
            ? new Color4(0.45, 0.50, 0.56, 0.22)
            : isUnconfirmed
              ? new Color4(0.56, 0.25, 0.88, 0.84)
              : new Color4(0.06, 0.64, 0.45, 0.58);
        }
      }
    }
  }, [
    sceneReady,
    data,
    selectedSku,
    selectedLocationIndex,
    rackFilter,
    tierFilter,
    hoveredTooltip?.location.index,
  ]);

  // Smooth camera focus when a location is explicitly requested
  useEffect(() => {
    if (!focusRequest || !sceneReady || !sceneRef.current || !cameraRef.current) return;
    const vis = slotsMapRef.current.get(focusRequest.index);
    if (!vis) return;

    // Ensure the target slot's rack is visible if another rack was isolated
    if (rackFilter !== 'ALL' && rackFilter !== vis.location.rack_id) {
      setRackFilter('ALL');
    }
    if (tierFilter !== null && tierFilter !== vis.location.tier) {
      setTierFilter(null);
    }

    const alpha = vis.facingDirZ > 0 ? Math.PI / 2 - 0.22 : -Math.PI / 2 + 0.22;
    animateCamera(sceneRef.current, cameraRef.current, vis.centerWorld.clone(), alpha, 1.38, 3.35);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [focusRequest, sceneReady]);

  const focusRackCamera = (rack: RackFilterId, side: S2Side = s2Side, tier: number | null = tierFilter) => {
    if (!sceneRef.current || !cameraRef.current) return;
    if (rack === 'ALL') {
      const targetY = tier !== null ? data.warehouse.tier_heights_m[tier - 1] ?? 2.55 : OVERVIEW_TARGET.y;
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

    // Frame straight onto the open face of the isolated rack (slight 8 deg 3/4 perspective)
    let alpha = -Math.PI / 2 - 0.14;
    let zTarget = zRack;
    if (rack === 'S1') {
      // S1 front faces -Z -> camera on -Z side
      alpha = -Math.PI / 2 - 0.14;
    } else if (rack === 'S3') {
      // S3 front faces +Z -> camera on +Z side
      alpha = Math.PI / 2 + 0.14;
    } else if (rack === 'S2') {
      // S2 double-sided: aisle1 (01..06) faces +Z, aisle2 (07..12) faces -Z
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

  const handleResetView = () => {
    setRackFilter('ALL');
    setTierFilter(null);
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

  const handleRackPreset = (rack: RackFilterId) => {
    setRackFilter(rack);
    focusRackCamera(rack, s2Side, tierFilter);
  };

  const handleS2SideChange = (side: S2Side) => {
    setS2Side(side);
    focusRackCamera('S2', side, tierFilter);
  };

  const handleTierPreset = (tier: number | null) => {
    setTierFilter(tier);
    if (rackFilter !== 'ALL') {
      focusRackCamera(rackFilter, s2Side, tier);
      return;
    }
    if (!sceneRef.current || !cameraRef.current) return;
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

  return (
    <div className="viewport-wrap">
      <canvas ref={canvasRef} className="babylon-canvas" aria-label="Интерактивная 3D-сцена склада" />

      {/* Floating 3D Camera & Filter Toolbar */}
      <div className="scene-toolbar" role="toolbar" aria-label="Управление видом 3D-сцены">
        <div className="toolbar-group">
          <span className="toolbar-label">
            <Eye size={13} /> Стеллаж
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
            <Layers size={13} /> Ярус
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

        <button type="button" className="reset-view-btn" onClick={handleResetView}>
          <RotateCcw size={13} />
          Общий вид
        </button>
      </div>

      {/* Compact Legend */}
      <div className="scene-legend" aria-label="Условные обозначения">
        <span className="legend-item">
          <i className="swatch sw-box" /> Коробка (SKU)
        </span>
        <span className="legend-item">
          <i className="swatch sw-active" /> Выбранный SKU
        </span>
        <span className="legend-item">
          <i className="swatch sw-empty" /> Пусто
        </span>
        <span className="legend-item">
          <i className="swatch sw-warn" /> Нет SKU
        </span>
        <span className="legend-item">
          <i className="swatch sw-unconf" /> Не осмотрено
        </span>
      </div>

      {/* Hover Tooltip */}
      {hoveredTooltip && (
        <div
          className="scene-tooltip"
          style={{
            left: Math.min(hoveredTooltip.x + 16, window.innerWidth - 280),
            top: Math.max(12, hoveredTooltip.y - 16),
          }}
        >
          <div className="tooltip-top">
            <strong className="mono">{hoveredTooltip.location.index}</strong>
            <span
              className={`mini-badge tone-${STATUS_META[hoveredTooltip.location.status].tone}`}
            >
              {STATUS_META[hoveredTooltip.location.status].shortLabel}
            </span>
          </div>
          {hoveredTooltip.location.sku && hoveredTooltip.location.product_name ? (
            <div className="tooltip-product">
              <span className="mono">{hoveredTooltip.location.sku}</span> ·{' '}
              {hoveredTooltip.location.product_name}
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
