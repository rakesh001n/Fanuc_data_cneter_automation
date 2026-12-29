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
}: {
  data: Record<string, number>[]
  series: string[]
  unit: string
}) {
  return (
    <div className="trend" aria-label={`${series.join(', ')} chart (${unit})`}>
      <ResponsiveContainer width="100%" height="100%" minWidth={0}>
        <LineChart
          data={data}
          margin={{ left: 0, right: 10, top: 10, bottom: 0 }}
        >
          <CartesianGrid stroke="var(--border)" strokeDasharray="2 5" />
          <XAxis dataKey="t" hide />
          <YAxis width={40} fontSize={10} unit={unit} stroke="var(--muted)" />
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
