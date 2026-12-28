// SPDX-License-Identifier: Apache-2.0
//! Direct3D 11 off-screen renderer for the scene and the articulated model.
//! COM handles retain their resources. Graphics calls stay on the WinUI thread.
use crate::stage::{Group, Uniforms};
use sweepersim_gui_shared::{
    point_cloud::{self, PointCloud, CHUNK},
    robot_model::Image,
};
use windows::Win32::{
    Foundation::{E_FAIL, E_INVALIDARG, HMODULE},
    Graphics::{
        Direct3D::{Fxc::*, *},
        Direct3D11::*,
        Dxgi::Common::*,
    },
};
use windows_core::{s, Error, Result, PCSTR};
const COLOR: DXGI_FORMAT = DXGI_FORMAT_B8G8R8A8_UNORM;
const DEPTH: DXGI_FORMAT = DXGI_FORMAT_D24_UNORM_S8_UINT;
const STRIDE: u32 = 52;
/// Bytes of a point of the cloud.
const POINT: u32 = 16;

pub struct Renderer {
    device: ID3D11Device,
    context: ID3D11DeviceContext,
    layout: ID3D11InputLayout,
    vertex: ID3D11VertexShader,
    pixel: ID3D11PixelShader,
    filter: ID3D11SamplerState,
    blend: ID3D11BlendState,
    raster: ID3D11RasterizerState,
    /// For a scene's drawing: no faces turned away, and no depth written by
    /// what is seen through.
    one_sided: ID3D11RasterizerState,
    depth_kept: ID3D11DepthStencilState,
    /// For what is see-through and painted once: the stencil counts the pixel.
    once: ID3D11DepthStencilState,
    scene: ID3D11Buffer,
    group: ID3D11Buffer,
    mesh: Option<Mesh>,
    robot: Option<Mesh>,
    target: Option<Target>,
    samples: u32,
    dots: Dots,
}
/// The point cloud: a buffer for each chunk of points, to which only what is
/// new is added, and a square on the screen for each point.
struct Dots {
    layout: ID3D11InputLayout,
    vertex: ID3D11VertexShader,
    /// Each chunk's buffer and the points in it.
    buffers: Vec<(ID3D11Buffer, usize)>,
    /// The cloud the buffers hold.
    began: u64,
    /// The size of a dot in pixels; none while the cloud is not shown.
    size: Option<f32>,
}
struct Mesh {
    vertex: ID3D11Buffer,
    count: u32,
    index: Option<ID3D11Buffer>,
    groups: Vec<Group>,
    textures: Vec<ID3D11ShaderResourceView>,
}
struct Target {
    w: u32,
    h: u32,
    color: ID3D11Texture2D,
    view: ID3D11RenderTargetView,
    depth: ID3D11DepthStencilView,
    resolved: Option<ID3D11Texture2D>,
    staging: ID3D11Texture2D,
}

fn output<T>(init: impl FnOnce(*mut Option<T>) -> Result<()>) -> Result<T> {
    let mut value = None;
    init(&mut value)?;
    value.ok_or_else(|| Error::from_hresult(E_FAIL))
}
fn compile(entry: PCSTR, profile: PCSTR) -> Result<Vec<u8>> {
    const SOURCE: &[u8] = include_bytes!("stage.hlsl");
    unsafe {
        let blob = output(|out| {
            D3DCompile(
                SOURCE.as_ptr().cast(),
                SOURCE.len(),
                PCSTR::null(),
                None,
                None,
                entry,
                profile,
                D3DCOMPILE_OPTIMIZATION_LEVEL3,
                0,
                out,
                None,
            )
        })?;
        // The blob owns this range. Copy it before releasing the COM reference.
        Ok(
            std::slice::from_raw_parts(blob.GetBufferPointer().cast(), blob.GetBufferSize())
                .to_vec(),
        )
    }
}
fn device(driver: D3D_DRIVER_TYPE) -> Result<(ID3D11Device, ID3D11DeviceContext)> {
    let mut context = None;
    let device = output(|out| unsafe {
        D3D11CreateDevice(
            None,
            driver,
            HMODULE::default(),
            D3D11_CREATE_DEVICE_BGRA_SUPPORT,
            None,
            D3D11_SDK_VERSION,
            Some(out),
            None,
            Some(&mut context),
        )
    })?;
    Ok((device, context.ok_or_else(|| Error::from_hresult(E_FAIL))?))
}
fn buffer(
    device: &ID3D11Device,
    bind: D3D11_BIND_FLAG,
    size: usize,
    data: Option<&[u8]>,
) -> Result<ID3D11Buffer> {
    if size == 0 || size > u32::MAX as usize || data.is_some_and(|d| d.len() != size) {
        return Err(E_INVALIDARG.into());
    }
    let desc = D3D11_BUFFER_DESC {
        ByteWidth: size as u32,
        BindFlags: bind.0 as u32,
        Usage: if data.is_some() {
            D3D11_USAGE_IMMUTABLE
        } else {
            D3D11_USAGE_DEFAULT
        },
        ..Default::default()
    };
    let initial = data.map(|d| D3D11_SUBRESOURCE_DATA {
        pSysMem: d.as_ptr().cast(),
        ..Default::default()
    });
    output(|out| unsafe {
        device.CreateBuffer(&desc, initial.as_ref().map(std::ptr::from_ref), Some(out))
    })
}

impl Renderer {
    pub fn new() -> Result<Self> {
        let (device, context) =
            device(D3D_DRIVER_TYPE_HARDWARE).or_else(|_| device(D3D_DRIVER_TYPE_WARP))?;
        let samples = if [COLOR, DEPTH].iter().all(|&format| {
            unsafe { device.CheckMultisampleQualityLevels(format, 4) }.unwrap_or(0) > 0
        }) {
            4
        } else {
            1
        };
        let vs = compile(s!("vs"), s!("vs_4_0"))?;
        let ps = compile(s!("ps"), s!("ps_4_0"))?;
        let dots = compile(s!("dots"), s!("vs_4_0"))?;
        let point = [
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("BLENDINDICES"), DXGI_FORMAT_R32_UINT, 12),
        ]
        .map(|(name, format, offset)| D3D11_INPUT_ELEMENT_DESC {
            SemanticName: name,
            Format: format,
            AlignedByteOffset: offset,
            InputSlotClass: D3D11_INPUT_PER_INSTANCE_DATA,
            InstanceDataStepRate: 1,
            ..Default::default()
        });
        let attributes = [
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("NORMAL"), DXGI_FORMAT_R32G32B32_FLOAT, 12),
            (s!("COLOR"), DXGI_FORMAT_R32G32B32A32_FLOAT, 24),
            (s!("BLENDINDICES"), DXGI_FORMAT_R32_UINT, 40),
            (s!("TEXCOORD"), DXGI_FORMAT_R32G32_FLOAT, 44),
        ]
        .map(|(name, format, offset)| D3D11_INPUT_ELEMENT_DESC {
            SemanticName: name,
            Format: format,
            AlignedByteOffset: offset,
            InputSlotClass: D3D11_INPUT_PER_VERTEX_DATA,
            ..Default::default()
        });
        let sampler = D3D11_SAMPLER_DESC {
            Filter: D3D11_FILTER_MIN_MAG_MIP_LINEAR,
            AddressU: D3D11_TEXTURE_ADDRESS_CLAMP,
            AddressV: D3D11_TEXTURE_ADDRESS_CLAMP,
            AddressW: D3D11_TEXTURE_ADDRESS_CLAMP,
            MaxLOD: f32::MAX,
            ComparisonFunc: D3D11_COMPARISON_NEVER,
            ..Default::default()
        };
        let raster = D3D11_RASTERIZER_DESC {
            FillMode: D3D11_FILL_SOLID,
            CullMode: D3D11_CULL_NONE,
            DepthClipEnable: true.into(),
            MultisampleEnable: true.into(),
            ..Default::default()
        };
        let one_sided = D3D11_RASTERIZER_DESC {
            CullMode: D3D11_CULL_BACK,
            FrontCounterClockwise: true.into(),
            ..raster
        };
        let keep = D3D11_DEPTH_STENCILOP_DESC {
            StencilFailOp: D3D11_STENCIL_OP_KEEP,
            StencilDepthFailOp: D3D11_STENCIL_OP_KEEP,
            StencilPassOp: D3D11_STENCIL_OP_KEEP,
            StencilFunc: D3D11_COMPARISON_ALWAYS,
        };
        let depth_kept = D3D11_DEPTH_STENCIL_DESC {
            DepthEnable: true.into(),
            DepthWriteMask: D3D11_DEPTH_WRITE_MASK_ZERO,
            DepthFunc: D3D11_COMPARISON_LESS,
            FrontFace: keep,
            BackFace: keep,
            ..Default::default()
        };
        let first = D3D11_DEPTH_STENCILOP_DESC {
            StencilPassOp: D3D11_STENCIL_OP_INCR_SAT,
            StencilFunc: D3D11_COMPARISON_EQUAL,
            ..keep
        };
        let once = D3D11_DEPTH_STENCIL_DESC {
            StencilEnable: true.into(),
            StencilReadMask: 0xff,
            StencilWriteMask: 0xff,
            FrontFace: first,
            BackFace: first,
            ..depth_kept
        };
        let mut blend = D3D11_BLEND_DESC::default();
        blend.RenderTarget[0] = D3D11_RENDER_TARGET_BLEND_DESC {
            BlendEnable: true.into(),
            SrcBlend: D3D11_BLEND_SRC_ALPHA,
            DestBlend: D3D11_BLEND_INV_SRC_ALPHA,
            BlendOp: D3D11_BLEND_OP_ADD,
            SrcBlendAlpha: D3D11_BLEND_ONE,
            DestBlendAlpha: D3D11_BLEND_INV_SRC_ALPHA,
            BlendOpAlpha: D3D11_BLEND_OP_ADD,
            RenderTargetWriteMask: D3D11_COLOR_WRITE_ENABLE_ALL.0 as u8,
        };
        unsafe {
            Ok(Self {
                vertex: output(|p| device.CreateVertexShader(&vs, None, Some(p)))?,
                pixel: output(|p| device.CreatePixelShader(&ps, None, Some(p)))?,
                layout: output(|p| device.CreateInputLayout(&attributes, &vs, Some(p)))?,
                filter: output(|p| device.CreateSamplerState(&sampler, Some(p)))?,
                blend: output(|p| device.CreateBlendState(&blend, Some(p)))?,
                raster: output(|p| device.CreateRasterizerState(&raster, Some(p)))?,
                one_sided: output(|p| device.CreateRasterizerState(&one_sided, Some(p)))?,
                depth_kept: output(|p| device.CreateDepthStencilState(&depth_kept, Some(p)))?,
                once: output(|p| device.CreateDepthStencilState(&once, Some(p)))?,
                scene: buffer(
                    &device,
                    D3D11_BIND_CONSTANT_BUFFER,
                    std::mem::size_of::<Uniforms>(),
                    None,
                )?,
                group: buffer(
                    &device,
                    D3D11_BIND_CONSTANT_BUFFER,
                    std::mem::size_of::<Group>(),
                    None,
                )?,
                dots: Dots {
                    vertex: output(|p| device.CreateVertexShader(&dots, None, Some(p)))?,
                    layout: output(|p| device.CreateInputLayout(&point, &dots, Some(p)))?,
                    buffers: Vec::new(),
                    began: 0,
                    size: None,
                },
                context,
                device,
                samples,
                mesh: None,
                robot: None,
                target: None,
            })
        }
    }

    fn image(&self, image: &Image) -> Result<ID3D11ShaderResourceView> {
        let (w, h) = (image.width, image.height);
        if w == 0 || h == 0 || w > 8192 || h > 8192 || image.pixels.len() != (w * h * 4) as usize {
            return Err(E_INVALIDARG.into());
        }
        unsafe {
            let desc = D3D11_TEXTURE2D_DESC {
                Width: w,
                Height: h,
                ArraySize: 1,
                SampleDesc: DXGI_SAMPLE_DESC {
                    Count: 1,
                    Quality: 0,
                },
                Format: DXGI_FORMAT_R8G8B8A8_UNORM,
                MiscFlags: D3D11_RESOURCE_MISC_GENERATE_MIPS.0 as u32,
                BindFlags: (D3D11_BIND_RENDER_TARGET.0 | D3D11_BIND_SHADER_RESOURCE.0) as u32,
                ..Default::default()
            };
            let texture = output(|p| self.device.CreateTexture2D(&desc, None, Some(p)))?;
            self.context.UpdateSubresource(
                &texture,
                0,
                None,
                image.pixels.as_ptr().cast(),
                w * 4,
                0,
            );
            let view = output(|p| {
                self.device
                    .CreateShaderResourceView(&texture, None, Some(p))
            })?;
            self.context.GenerateMips(&view);
            Ok(view)
        }
    }
    pub fn upload(
        &mut self,
        data: &[u8],
        indices: &[u8],
        groups: Vec<Group>,
        images: &[&Image],
    ) -> Result<()> {
        self.mesh = Some(self.build(data, indices, groups, images)?);
        Ok(())
    }
    /// The articulated robot drawn into the scene.
    pub fn upload_robot(
        &mut self,
        data: &[u8],
        indices: &[u8],
        groups: Vec<Group>,
        images: &[&Image],
    ) -> Result<()> {
        self.robot = Some(self.build(data, indices, groups, images)?);
        Ok(())
    }
    fn build(
        &self,
        data: &[u8],
        indices: &[u8],
        groups: Vec<Group>,
        images: &[&Image],
    ) -> Result<Mesh> {
        let count = data.len() / STRIDE as usize;
        let n = indices.len() / 4;
        if count == 0
            || count > 5_100_000
            || data.len() != count * STRIDE as usize
            || n > 16_000_000
            || indices.len() != n * 4
            || groups.is_empty() != indices.is_empty()
            || groups.len() > 100_000
            || groups.iter().any(|g| {
                g.link >= 32
                    || (g.start as usize + g.count as usize) > n
                    || g.count % 3 != 0
                    || g.texture < -1
                    || (g.texture >= 0 && g.texture as usize >= images.len())
            })
            || indices
                .chunks_exact(4)
                .any(|bytes| u32::from_le_bytes(bytes.try_into().unwrap()) as usize >= count)
        {
            return Err(E_INVALIDARG.into());
        }
        let vertex = buffer(
            &self.device,
            D3D11_BIND_VERTEX_BUFFER,
            data.len(),
            Some(data),
        )?;
        let index = if indices.is_empty() {
            None
        } else {
            Some(buffer(
                &self.device,
                D3D11_BIND_INDEX_BUFFER,
                indices.len(),
                Some(indices),
            )?)
        };
        let textures = images
            .iter()
            .map(|image| self.image(image))
            .collect::<Result<Vec<_>>>()?;
        Ok(Mesh {
            vertex,
            index,
            textures,
            groups,
            count: count as u32,
        })
    }

    fn resize(&mut self, w: u32, h: u32) -> Result<()> {
        if self.target.as_ref().is_some_and(|t| t.w == w && t.h == h) {
            return Ok(());
        }
        unsafe {
            self.context.OMSetRenderTargets(None, None);
            self.target = None;
            let make = |desc: &D3D11_TEXTURE2D_DESC| {
                output(|out| self.device.CreateTexture2D(desc, None, Some(out)))
            };
            let mut desc = D3D11_TEXTURE2D_DESC {
                Width: w,
                Height: h,
                ArraySize: 1,
                MipLevels: 1,
                Format: DEPTH,
                SampleDesc: DXGI_SAMPLE_DESC {
                    Count: self.samples,
                    Quality: 0,
                },
                BindFlags: D3D11_BIND_DEPTH_STENCIL.0 as u32,
                ..Default::default()
            };
            let z = make(&desc)?;
            let depth = output(|out| self.device.CreateDepthStencilView(&z, None, Some(out)))?;
            desc.Format = COLOR;
            desc.BindFlags = D3D11_BIND_RENDER_TARGET.0 as u32;
            let color = make(&desc)?;
            let view = output(|out| self.device.CreateRenderTargetView(&color, None, Some(out)))?;
            desc.SampleDesc.Count = 1;
            desc.BindFlags = 0;
            let resolved = if self.samples == 1 {
                None
            } else {
                Some(make(&desc)?)
            };
            desc.Usage = D3D11_USAGE_STAGING;
            desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ.0 as u32;
            let staging = make(&desc)?;
            self.target = Some(Target {
                w,
                h,
                color,
                view,
                depth,
                resolved,
                staging,
            });
        }
        Ok(())
    }

    /// The cloud that the next pictures show, with the size of its dots in
    /// pixels, or none.
    pub fn show_cloud(&mut self, cloud: Option<(&PointCloud, f32)>) -> Result<()> {
        self.dots.size = cloud.map(|(_, size)| size);
        let Some((cloud, _)) = cloud else {
            return Ok(());
        };
        if self.dots.began != cloud.began {
            self.dots.buffers.iter_mut().for_each(|(_, held)| *held = 0);
            self.dots.began = cloud.began;
        }
        for (i, chunk) in cloud.chunks.iter().enumerate() {
            if i == self.dots.buffers.len() {
                let room = CHUNK * POINT as usize;
                let made = buffer(&self.device, D3D11_BIND_VERTEX_BUFFER, room, None)?;
                self.dots.buffers.push((made, 0));
            }
            let (buffer, held) = &mut self.dots.buffers[i];
            if *held < chunk.len() {
                let part = D3D11_BOX {
                    left: *held as u32 * POINT,
                    right: chunk.len() as u32 * POINT,
                    bottom: 1,
                    back: 1,
                    ..Default::default()
                };
                let new = chunk[*held..].as_ptr().cast();
                unsafe {
                    self.context
                        .UpdateSubresource(&*buffer, 0, Some(&part), new, 0, 0)
                };
                *held = chunk.len();
            }
        }
        Ok(())
    }

    /// Draw the groups of the main mesh that `shown` names.
    pub fn draw(
        &mut self,
        w: u32,
        h: u32,
        scene: &Uniforms,
        shown: &[bool],
        pixels: &mut [u8],
    ) -> Result<()> {
        self.render(w, h, scene, shown, None, None, [&[], &[]], pixels)
    }

    /// Draw the main mesh, then the robot with its own joints, then loose
    /// triangles (`overlay`, vertices in the space of `scene`), all sharing one
    /// depth buffer so that each hides what lies behind it. The first of the
    /// overlay is see-through and paints each pixel once; the second is opaque. `shown` says for
    /// each group of the main mesh, and `robot` for each of the robot's,
    /// whether it is drawn. A main mesh that is a scene's drawing names in
    /// `glass` its groups that are seen through: they are drawn last.
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        w: u32,
        h: u32,
        scene: &Uniforms,
        shown: &[bool],
        glass: Option<&[bool]>,
        robot: Option<(&Uniforms, &[bool])>,
        overlay: [&[u8]; 2],
        pixels: &mut [u8],
    ) -> Result<()> {
        if w == 0 || h == 0 || w > 4096 || h > 4096 || pixels.len() != (w * h * 4) as usize {
            return Err(E_INVALIDARG.into());
        }
        self.resize(w, h)?;
        let target = self.target.as_ref().unwrap();
        let mesh = self
            .mesh
            .as_ref()
            .ok_or_else(|| Error::from_hresult(E_INVALIDARG))?;
        let loose = |data: &[u8]| {
            (!data.is_empty())
                .then(|| self.build(data, &[], Vec::new(), &[]))
                .transpose()
        };
        let [band, extra] = [loose(overlay[0])?, loose(overlay[1])?];
        let robot = robot.zip(self.robot.as_ref());
        let c = &self.context;
        // The sizes of both constant buffers are checked against the shader layout in stage.rs.
        unsafe {
            c.UpdateSubresource(&self.scene, 0, None, std::ptr::from_ref(scene).cast(), 0, 0);
            c.OMSetRenderTargets(Some(&[Some(target.view.clone())]), &target.depth);
            c.ClearRenderTargetView(&target.view, &scene.background);
            c.ClearDepthStencilView(
                &target.depth,
                (D3D11_CLEAR_DEPTH.0 | D3D11_CLEAR_STENCIL.0) as u32,
                1.,
                0,
            );
            c.RSSetViewports(Some(&[D3D11_VIEWPORT {
                Width: w as f32,
                Height: h as f32,
                MaxDepth: 1.,
                ..Default::default()
            }]));
            c.RSSetState(&self.raster);
            c.IASetInputLayout(&self.layout);
            c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            c.VSSetShader(&self.vertex, None);
            c.PSSetShader(&self.pixel, None);
            let buffers = [Some(self.scene.clone()), Some(self.group.clone())];
            c.VSSetConstantBuffers(0, Some(&buffers));
            c.PSSetConstantBuffers(0, Some(&buffers));
            c.PSSetSamplers(0, Some(&[Some(self.filter.clone())]));
            c.OMSetBlendState(&self.blend, None, u32::MAX);
            if glass.is_some() {
                c.RSSetState(&self.one_sided);
            }
            self.pass(mesh, shown);
            c.RSSetState(&self.raster);
            if let Some(((joints, shown), mesh)) = robot {
                c.UpdateSubresource(
                    &self.scene,
                    0,
                    None,
                    std::ptr::from_ref(joints).cast(),
                    0,
                    0,
                );
                self.pass(mesh, shown);
            }
            c.UpdateSubresource(&self.scene, 0, None, std::ptr::from_ref(scene).cast(), 0, 0);
            if let Some(mesh) = &band {
                c.OMSetDepthStencilState(&self.once, 0);
                self.pass(mesh, &[]);
                c.OMSetDepthStencilState(None, 0);
            }
            if let Some(mesh) = &extra {
                self.pass(mesh, &[]);
            }
            if let Some(size) = self.dots.size {
                self.points(size * 2. / w as f32, size * 2. / h as f32);
            }
            if let Some(glass) = glass {
                c.UpdateSubresource(&self.scene, 0, None, std::ptr::from_ref(scene).cast(), 0, 0);
                c.RSSetState(&self.one_sided);
                c.OMSetDepthStencilState(&self.depth_kept, 0);
                self.pass(mesh, glass);
                c.OMSetDepthStencilState(None, 0);
            }
            if let Some(resolved) = &target.resolved {
                c.ResolveSubresource(resolved, 0, &target.color, 0, COLOR);
            }
            c.CopyResource(
                &target.staging,
                target.resolved.as_ref().unwrap_or(&target.color),
            );
            let mut map = D3D11_MAPPED_SUBRESOURCE::default();
            c.Map(&target.staging, 0, D3D11_MAP_READ, 0, Some(&mut map))?;
            // D3D supplies h rows with driver-specific pitch. Copy only initialized BGRA bytes.
            let stride = w as usize * 4;
            if map.pData.is_null() || (map.RowPitch as usize) < stride {
                c.Unmap(&target.staging, 0);
                return Err(E_FAIL.into());
            }
            for (row, dst) in pixels.chunks_exact_mut(stride).enumerate() {
                let src = map.pData.cast::<u8>().add(row * map.RowPitch as usize);
                std::ptr::copy_nonoverlapping(src, dst.as_mut_ptr(), stride);
            }
            c.Unmap(&target.staging, 0);
        }
        Ok(())
    }

    /// The cloud's dots, `across` by `down` in clip space; leaves the pipeline
    /// as it found it.
    ///
    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn points(&self, across: f32, down: f32) {
        let c = &self.context;
        let [echo, mirrored] = point_cloud::colours();
        let group = Group {
            texture: -1,
            color: [echo[0], echo[1], echo[2], 1.],
            emission: mirrored,
            metal: point_cloud::NEARER,
            pad: [across, down],
            ..Default::default()
        };
        c.UpdateSubresource(
            &self.group,
            0,
            None,
            std::ptr::from_ref(&group).cast(),
            0,
            0,
        );
        c.IASetInputLayout(&self.dots.layout);
        c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
        c.VSSetShader(&self.dots.vertex, None);
        for (buffer, held) in &self.dots.buffers {
            if *held > 0 {
                c.IASetVertexBuffers(0, 1, Some(&Some(buffer.clone())), Some(&POINT), Some(&0));
                c.DrawInstanced(4, *held as u32, 0, 0);
            }
        }
        c.IASetInputLayout(&self.layout);
        c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        c.VSSetShader(&self.vertex, None);
    }

    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn pass(&self, mesh: &Mesh, shown: &[bool]) {
        let c = &self.context;
        c.IASetVertexBuffers(
            0,
            1,
            Some(&Some(mesh.vertex.clone())),
            Some(&STRIDE),
            Some(&0),
        );
        if let Some(index) = &mesh.index {
            c.IASetIndexBuffer(index, DXGI_FORMAT_R32_UINT, 0);
            for (part, _) in mesh.groups.iter().zip(shown).filter(|(_, &shown)| shown) {
                c.UpdateSubresource(&self.group, 0, None, std::ptr::from_ref(part).cast(), 0, 0);
                let image = mesh.textures.get(part.texture as usize).cloned();
                c.PSSetShaderResources(0, Some(&[image]));
                c.DrawIndexed(part.count, part.start, 0);
            }
        } else {
            let plain = Group {
                texture: -1,
                ..Default::default()
            };
            c.UpdateSubresource(
                &self.group,
                0,
                None,
                std::ptr::from_ref(&plain).cast(),
                0,
                0,
            );
            c.Draw(mesh.count, 0);
        }
    }
}
