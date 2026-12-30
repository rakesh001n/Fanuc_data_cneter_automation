import {
  CartesianGrid,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts'
export function Trend({
  data,
  series,
  unit,
  timeSeries = false,
}: {
  data: Record<string, number>[]
  series: string[]
  unit: string
  timeSeries?: boolean
}) {
  return (
    <div className="trend" aria-label={`${series.join(', ')} chart (${unit})`}>
      <ResponsiveContainer width="100%" height="100%" minWidth={0}>
        <LineChart
          data={data}
          margin={{ left: 0, right: 10, top: 10, bottom: 0 }}
        >
          <CartesianGrid stroke="var(--border)" strokeDasharray="2 5" />
          <XAxis dataKey="t" hide={!timeSeries} type={timeSeries ? 'number' : 'category'}
            domain={['dataMin', 'dataMax']} unit="s" fontSize={10} tickFormatter={v => Number(v).toFixed(1)} />
          <YAxis width={55} fontSize={10} unit={unit} stroke="var(--muted)"
            domain={timeSeries ? ([lo, hi]: readonly [number, number]) => {
              const middle = (lo + hi) / 2
              const radius = Math.max(0.5, (hi - lo) * 0.55)
              return [middle - radius, middle + radius]
            } : undefined} tickFormatter={v => Number(v.toFixed(2)).toString()}/>
          <Tooltip
            contentStyle={{
              background: 'var(--panel)',
              borderColor: 'var(--border)',
            }}
          />
          {series.map((s, i) => (
            <Line
              dataKey={s}
              key={s}
              dot={false}
              strokeWidth={2}
              isAnimationActive={false}
              stroke={
                [
                  '#ffd400',
                  '#60a5fa',
                  '#34d399',
                  '#a78bfa',
                  '#fb7185',
                  '#f59e0b',
                ][i]
              }
            />
          ))}
        </LineChart>
      </ResponsiveContainer>
    </div>
  )
}
