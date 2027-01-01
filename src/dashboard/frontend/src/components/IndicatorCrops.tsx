import { confidenceLabel, type Region, type Snapshot } from '../services/monitorService'
import { Empty } from './common'

export function IndicatorCrops({ data, regions }: {
  data: Snapshot
  regions: (Region & { server: string })[]
}) {
  const width = data.width ?? 0
  const height = data.height ?? 0
  const crops = regions.filter(({ bbox: [x, y, right, bottom] }) =>
    x >= 0 && y >= 0 && x < right && y < bottom && right <= width && bottom <= height)
  if (!data.matchedRgb) return <Empty>Waiting for the matching RGB frame.</Empty>
  if (!crops.length) return <Empty>No reported boxes fit the image dimensions.</Empty>
  return <div className="roi-grid">
    {crops.map(({ server, component, bbox: [x, y, right, bottom], color, confidence }, index) =>
      <figure key={index}>
        <svg role="img" aria-label={`${component} indicator crop`}
          viewBox={`${x} ${y} ${right - x} ${bottom - y}`} preserveAspectRatio="xMidYMid slice"
          style={{ width: right - x, height: bottom - y, maxWidth: '100%', display: 'block' }}>
          <image width={width} height={height} href={`data:image/jpeg;base64,${data.matchedRgb}`} />
        </svg>
        <figcaption>{server} · {component} · {color} · {confidenceLabel(confidence)}</figcaption>
      </figure>)}
  </div>
}
