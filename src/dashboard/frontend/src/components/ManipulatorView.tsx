import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import URDFLoader, { type URDFRobot } from 'urdf-loader'
import type { ArmPositions } from '../services/moveitRosbridgeService'
import type { Snapshot } from '../services/monitorService'
import { Badge, Panel } from './common'

function releaseMeshes(root: THREE.Object3D) {
  root.traverse(obj => {
    if (obj instanceof THREE.Mesh || obj instanceof THREE.LineSegments) {
      obj.geometry.dispose()
      const materials = Array.isArray(obj.material) ? obj.material : [obj.material]
      materials.forEach(material => material.dispose())
    }
  })
}

export function ManipulatorView({
  data,
  previewJointValues,
}: {
  data: Snapshot
  previewJointValues?: ArmPositions | null
}) {
  const host = useRef<HTMLDivElement>(null)
  const robot = useRef<URDFRobot | null>(null)
  const rack = useRef<URDFRobot | null>(null)
  const lastPose = useRef<Record<string, number>>({})
  const previewPose = useRef<ArmPositions | null>(null)
  const redraw = useRef<() => void>(() => {})
  const [message, setMessage] = useState('Loading simulation model…')
  const sample = data.telemetry?.streams.joints
  const state = data.state === 'disconnected' ? 'disconnected' : sample?.state ?? 'waiting'
  useEffect(() => {
    if (sample?.state === 'live' && sample.value) {
      Object.assign(lastPose.current, sample.value)
    }
  }, [sample])
  useEffect(() => {
    previewPose.current = previewJointValues ?? null
    if (robot.current?.setJointValues(previewPose.current ?? lastPose.current)) {
      redraw.current()
    }
  }, [previewJointValues, sample])
  useEffect(() => {
    const element = host.current!
    let renderer: THREE.WebGLRenderer
    try {
      renderer = new THREE.WebGLRenderer({antialias: true})
    } catch {
      setMessage('WebGL is unavailable in this browser.')
      return
    }
    let stopped = false
    const scene = new THREE.Scene()
    scene.background = new THREE.Color(0x192330)
    const camera = new THREE.PerspectiveCamera(38, 1, 0.02, 30)
    camera.up.set(0, 0, 1)
    camera.position.set(2.3, -2.3, 1.65)
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(0, 0, 0.65)
    controls.update()
    scene.add(new THREE.AmbientLight(0xffffff, 1.8))
    const light = new THREE.DirectionalLight(0xffffff, 2.5)
    light.position.set(2, -3, 4)
    scene.add(light)
    const grid = new THREE.GridHelper(3, 15)
    grid.rotation.x = Math.PI / 2
    scene.add(grid)
    const draw = () => { if (!stopped) renderer.render(scene, camera) }
    redraw.current = draw
    controls.addEventListener('change', draw)
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    element.appendChild(renderer.domElement)
    const resize = new ResizeObserver(() => {
      const {clientWidth: width, clientHeight: height} = element
      if (!width || !height) return
      renderer.setSize(width, height)
      camera.aspect = width / height
      camera.updateProjectionMatrix()
      draw()
    })
    resize.observe(element)
    const manager = new THREE.LoadingManager()
    let model: URDFRobot | undefined
    let rackModel: URDFRobot | undefined
    let failed = false
    manager.onError = (url) => {
      failed = true
      if (!stopped) setMessage(`Model asset failed: ${url}`)
    }
    manager.onLoad = () => {
      if (!model || !rackModel) return
      if (stopped) {
        releaseMeshes(model)
        releaseMeshes(rackModel)
        return
      }
      if (failed) return
      robot.current = model
      rack.current = rackModel
      model.setJointValues(previewPose.current ?? lastPose.current)
      rackModel.setJointValues({})
      // Match the validated rack-3 parking transform used by the MoveIt scene.
      rackModel.position.set(0.85, 0, 0)
      rackModel.rotation.set(0, 0, -Math.PI / 2)
      scene.add(model)
      scene.add(rackModel)
      setMessage('CRX-10iA/L + static Rack 3 · drag to orbit, scroll to zoom.')
      draw()
    }
    new URDFLoader(manager).load('/robot/amr.urdf', loaded => { model = loaded }, undefined, manager.onError)
    new URDFLoader(manager).load('/robot/rack.urdf', loaded => { rackModel = loaded }, undefined, manager.onError)
    return () => {
      stopped = true
      redraw.current = () => {}
      robot.current = null
      rack.current = null
      resize.disconnect()
      controls.dispose()
      releaseMeshes(scene)
      renderer.dispose()
      renderer.domElement.remove()
    }
  }, [])
  return <Panel title="Manipulator view" extra={<Badge>JOINTS · {state.toUpperCase()}</Badge>}>
      <div ref={host} aria-label="Three.js robot model" style={{height: 320, width: '100%'}} />
      <p>{message}</p>
      <small>{previewJointValues ? 'Local target preview · not sent to ROS.' :
        state === 'live' ? `/joint_states · ROS ${sample?.capture ?? '—'}` :
        Object.keys(lastPose.current).length ? 'Holding last observed pose.' : 'No joint sample yet; model shown at reference pose.'}</small>
  </Panel>
}
