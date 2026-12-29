export function download(name: string, data: BlobPart, type: string) {
  const url = URL.createObjectURL(new Blob([data], { type }))
  const a = document.createElement('a')
  a.href = url
  a.download = name
  a.click()
  setTimeout(() => URL.revokeObjectURL(url), 5000)
}
export const json = (name: string, data: unknown) =>
  download(name + '.json', JSON.stringify(data, null, 2), 'application/json')
export function csv(name: string, rows: (string | number)[][]) {
  download(
    name + '.csv',
    rows
      .map((row) =>
        row.map((x) => `"${String(x).replaceAll('"', '""')}"`).join(','),
      )
      .join('\r\n'),
    'text/csv',
  )
}
export const clock = (t: number) =>
  new Date(t).toLocaleTimeString([], { hour12: false })
export const duration = (ms: number) => `${Math.max(0, Math.round(ms / 1000))}s`
